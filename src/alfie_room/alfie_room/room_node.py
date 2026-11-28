"""
room_node — on-demand visual room recognition service.

Alfie has no map or metric localization, so "which room am I in?" is answered by
*appearance*: does the current camera view look like a room he's been taught? This
node owns that capability and exposes it to the conversation agent over a tiny
local HTTP endpoint (mirroring how the agent already reaches the QMD search
daemon), keeping the vision model out of the LLM process.

What it does:
  * Subscribes to the left wide eye
    (``stereo_camera/left_wide/image_raw/compressed``) and keeps only the
    latest JPEG (BEST_EFFORT depth-1, matching the camera publisher).
  * Lazily loads a DINOv2 image encoder (``encoder.Encoder``) on the first
    request — no VRAM is held while idle.
  * Embeds views and matches them against a persistent ``RoomStore`` of taught
    rooms. A room is learned from a head sweep, not one frame: the agent turns
    the head through its stops and calls ``/capture`` at each, then hands the
    capture ids to ``/teach`` (or ``/classify``). The node never moves the
    robot; the head belongs to the agent's mux input.
  * Serves on ``127.0.0.1:<http_port>`` (JSON bodies, all optional):
      - ``POST /capture  {"fresh": true, "label": ...}`` -> ``{"capture": id}``:
        embed a frame (with ``fresh``, the first one to arrive after the
        request, so a just-settled head isn't seen mid-turn) and keep it in a
        small buffer.
      - ``POST /classify {"captures": [ids], "interim": false}`` -> best-matching
        room + scores, over those views (default: the current view). ``interim``
        skips the log line and the ``room`` telemetry (a sweep checking whether
        it can stop early).
      - ``POST /teach    {"name": ..., "captures": [ids], "replace": false}``
        -> remember those views (default: the current view) as that room.
      - ``POST /forget   {"name": ...}`` -> drop a room.
      - ``GET  /rooms`` -> the known-room list.
  * Publishes a latched ``room`` String after each classify (telemetry / other
    consumers), and best-effort mirrors the known-room names into the Obsidian
    vault (``<vault_root>/alfie/rooms.md``) so the user can see what Alfie knows.

Everything vision runs on the HTTP worker threads; ROS callbacks only stash the
latest frame under a lock, so the node stays responsive and inference never
blocks the ROS executor.
"""
import itertools
import json
import os
import threading
from collections import OrderedDict
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from alfie_room.room_store import RoomStore

# Fallback source for the encoder when `model_path` is missing: the Transformers.js
# ONNX export of facebook/dinov2-small (the same ViT-S/14 weights torch.hub's
# dinov2_vits14 uses). Its first output is last_hidden_state (1, tokens, 384),
# already layer-normed, so Encoder._pool's CLS pick matches the torch.hub
# export. Fetched once and copied to `model_path`; every later start loads that
# file and never touches the network.
MODEL_REPO_ID = 'onnx-community/dinov2-small'
MODEL_REPO_FILE = 'onnx/model.onnx'

# Captures kept for a later /teach or /classify (a sweep is ~9; a few sweeps'
# worth leaves room for concurrent callers).
MAX_CAPTURES = 64
FRESH_FRAME_TIMEOUT_S = 1.0


def _internet_available(host='huggingface.co', port=443, timeout=3.0):
    import socket
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


class RoomNode(Node):
    def __init__(self):
        super().__init__('room_node')

        # --- parameters -------------------------------------------------------
        self.left_topic = self.declare_parameter(
            'left_topic', 'stereo_camera/left_wide/image_raw/compressed').value
        self.http_port = int(self.declare_parameter('http_port', 8182).value)
        self.model_path = os.path.expanduser(self.declare_parameter(
            'model_path', '~/alfiebot_ws/models/dinov2_vits14.onnx').value)
        # Encoder input, multiples of 14: the 352x256 frame center-cropped.
        self.input_width = int(self.declare_parameter('input_width', 350).value)
        self.input_height = int(self.declare_parameter('input_height', 252).value)
        store_path = self.declare_parameter(
            'store_path', '~/alfiebot_ws/data/rooms/rooms.json').value
        sim_threshold = float(self.declare_parameter('sim_threshold', 0.6).value)
        margin = float(self.declare_parameter('margin', 0.08).value)
        # A learning sweep adds 9 views; 45 keeps the last 5 sweeps of a room.
        max_exemplars = int(self.declare_parameter('max_exemplars_per_room', 45).value)
        self.vault_root = self.declare_parameter('vault_root', '~/obsidian').value

        meta = {'encoder': os.path.basename(self.model_path),
                'input': f'{self.input_width}x{self.input_height}'}
        self.store = RoomStore(store_path, sim_threshold=sim_threshold,
                               margin=margin,
                               max_exemplars_per_room=max_exemplars, meta=meta)
        # Thresholds can be tuned live: ros2 param set /alfie/room_node sim_threshold 0.6
        self.add_on_set_parameters_callback(self._on_params)
        for key, (old, new) in self.store.meta_mismatch().items():
            self.get_logger().warn(
                f'rooms in {store_path} were learned with {key}={old}, the encoder '
                f'now uses {new}: scores are not comparable; forget and re-learn them.')

        # --- frame cache (written by ROS callbacks, read by HTTP workers) -----
        self._frame_cv = threading.Condition()
        self._left_jpeg = None
        self._frame_seq = 0

        # --- captures (embeddings awaiting /teach or /classify) ---------------
        self._captures = OrderedDict()   # id -> {"vec", "label"}
        self._capture_ids = itertools.count(1)
        self._capture_lock = threading.Lock()

        # --- encoder (lazy) ---------------------------------------------------
        self._encoder = None
        self._encoder_lock = threading.Lock()
        self._encoder_error = None
        self._fetching = False
        self._fetch_error = None

        # Missing model: fetch it once in the background so the first
        # classify/teach doesn't stall on an ~89 MB download. Offline, the node
        # still comes up; requests report the missing model until it appears.
        if not os.path.exists(self.model_path):
            self._fetching = True
            threading.Thread(target=self._fetch_model, daemon=True).start()

        # --- ROS I/O ----------------------------------------------------------
        # Match the camera publisher: BEST_EFFORT, keep-last depth 1 (latest frame).
        cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, self.left_topic,
                                 self._on_left, cam_qos)

        # Latched current-room telemetry so late subscribers still get the value.
        room_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.room_pub = self.create_publisher(String, 'room', room_qos)

        # --- HTTP server thread ----------------------------------------------
        self._httpd = self._make_server()
        self._http_thread = threading.Thread(
            target=self._httpd.serve_forever, daemon=True)
        self._http_thread.start()

        self.get_logger().info(
            f'room_node up: HTTP on 127.0.0.1:{self.http_port}, '
            f'model={self.model_path} @ {self.input_width}x{self.input_height}, '
            f'{len(self.store.rooms())} room(s) known.')
        self._write_rooms_md()  # reflect current known rooms at startup

    # --- ROS callbacks (keep tiny) -------------------------------------------

    def _on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'sim_threshold':
                self.store.sim_threshold = float(p.value)
            elif p.name == 'margin':
                self.store.margin = float(p.value)
            else:
                continue
            self.get_logger().info(f'{p.name} -> {float(p.value)}')
        return SetParametersResult(successful=True)

    def _on_left(self, msg):
        with self._frame_cv:
            self._left_jpeg = bytes(msg.data)
            self._frame_seq += 1
            self._frame_cv.notify_all()

    def _snapshot_frame(self, fresh=False):
        """Return the latest left-eye JPEG bytes, or None if none has arrived.

        With ``fresh``, wait (up to FRESH_FRAME_TIMEOUT_S) for a frame that
        arrives after this call, so a view taken right after a head move is
        not the one cached while it was still turning.
        """
        with self._frame_cv:
            if fresh:
                seq = self._frame_seq
                if not self._frame_cv.wait_for(lambda: self._frame_seq > seq,
                                               timeout=FRESH_FRAME_TIMEOUT_S):
                    return None
            return self._left_jpeg

    # --- model fetch (one-time, background) -----------------------------------

    def _fetch_model(self):
        """Download the encoder to `model_path` once; never raises."""
        log = self.get_logger()
        try:
            if not _internet_available():
                self._fetch_error = 'no internet for the one-time download'
                log.error(f'room model missing at {self.model_path} and no '
                          'internet; room recognition is off until it is present.')
                return
            import shutil
            import tempfile
            from huggingface_hub import hf_hub_download
            log.info(f'room model missing; downloading {MODEL_REPO_ID}/'
                     f'{MODEL_REPO_FILE} -> {self.model_path} (first run only)')
            out_dir = os.path.dirname(os.path.abspath(self.model_path))
            os.makedirs(out_dir, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=out_dir) as tmp:
                src = hf_hub_download(MODEL_REPO_ID, MODEL_REPO_FILE,
                                      local_dir=tmp)
                part = self.model_path + '.part'
                shutil.move(src, part)
                os.replace(part, self.model_path)  # atomic: never a half file
            log.info(f'room model cached at {self.model_path}')
        except Exception as e:
            self._fetch_error = f'download failed: {e}'
            log.error(f'room model download failed ({e}); room recognition '
                      'is off until the model is present.')
        finally:
            self._fetching = False

    # --- encoder (lazy load) --------------------------------------------------

    def _get_encoder(self):
        """Build the encoder on first use; returns (encoder, error_str)."""
        if self._encoder is not None:
            return self._encoder, None
        with self._encoder_lock:
            if self._encoder is not None:
                return self._encoder, None
            if self._encoder_error is not None:
                return None, self._encoder_error
            if not os.path.exists(self.model_path):
                # Not cached as _encoder_error: the file may still arrive (a
                # background fetch, or a manual copy), so re-check every request.
                if self._fetching:
                    return None, ('room model is still downloading; '
                                  'try again in a minute')
                err = (f'model not found at {self.model_path}'
                       + (f' ({self._fetch_error})' if self._fetch_error else '')
                       + ' — connect to the internet and restart room_node, '
                       'or run scripts/export_dinov2_onnx.py')
                self.get_logger().error(err)
                return None, err
            try:
                from alfie_room.encoder import Encoder
                self.get_logger().info(f'Loading encoder {self.model_path} ...')
                self._encoder = Encoder(self.model_path,
                                        input_width=self.input_width,
                                        input_height=self.input_height)
                self.get_logger().info(
                    f'Encoder ready (providers={self._encoder.providers}).')
            except Exception as e:
                self._encoder_error = f'failed to load encoder: {e}'
                self.get_logger().error(self._encoder_error)
                return None, self._encoder_error
        return self._encoder, None

    def _current_embedding(self, fresh=False):
        """Embed the current left-eye view; returns (vec, error_str)."""
        enc, err = self._get_encoder()
        if enc is None:
            return None, err
        jpeg = self._snapshot_frame(fresh)
        if jpeg is None:
            return None, ('no new camera frame within '
                          f'{FRESH_FRAME_TIMEOUT_S:.0f} s' if fresh
                          else 'no camera frame received yet')
        try:
            vec = enc.embed_jpeg(jpeg)
        except Exception as e:
            return None, f'embedding failed: {e}'
        if vec is None:
            return None, 'could not decode camera frame'
        return vec, None

    def _views(self, body):
        """The views a request is about: its ``captures`` ids, else the current
        view. Returns (list of vecs, error_str)."""
        ids = body.get('captures')
        if ids is None:
            vec, err = self._current_embedding(bool(body.get('fresh')))
            return ([vec] if vec is not None else []), err
        if not isinstance(ids, list) or not ids:
            return [], 'captures must be a non-empty list of capture ids'
        with self._capture_lock:
            missing = [i for i in ids if i not in self._captures]
            vecs = [self._captures[i]['vec'] for i in ids if i in self._captures]
        if missing:
            return [], f'unknown or expired capture id(s): {missing}'
        return vecs, None

    # --- request handlers (called from HTTP worker threads) -------------------

    def handle_capture(self, body):
        vec, err = self._current_embedding(bool(body.get('fresh', True)))
        if err:
            return {'error': err}
        with self._capture_lock:
            cid = next(self._capture_ids)
            self._captures[cid] = {'vec': vec, 'label': body.get('label')}
            while len(self._captures) > MAX_CAPTURES:
                self._captures.popitem(last=False)
        return {'capture': cid}

    def handle_classify(self, body):
        vecs, err = self._views(body)
        if err:
            return {'error': err}
        result = self.store.classify(vecs)
        if body.get('interim'):     # a sweep checking whether it can stop early
            return result
        self.get_logger().info(
            f"classify ({result['views']} view(s)): {result.get('room') or 'unknown'}"
            f" | best {result.get('best_guess')} {result['score']:.3f}, runner-up "
            f"{result.get('runner_up')} {result['runner_up_score']:.3f}")
        # Publish latched telemetry: the room, or "unknown".
        msg = String()
        msg.data = result.get('room') or 'unknown'
        self.room_pub.publish(msg)
        return result

    def handle_teach(self, body):
        name = ' '.join(str(body.get('name') or '').split())
        if not name:
            return {'error': 'a room name is required'}
        vecs, err = self._views(body)
        if err:
            return {'error': err}
        # Re-teaching "Kitchen" adds to "kitchen" rather than making a twin.
        name = self.store.find(name) or name
        replace = bool(body.get('replace'))
        count = self.store.teach(name, vecs, replace=replace)
        self._write_rooms_md()
        self.get_logger().info(
            f"Taught room '{name}': {len(vecs)} view(s)"
            f"{' (replaced)' if replace else ''}, now {count} exemplar(s).")
        return {'taught': name, 'views_added': len(vecs), 'exemplars': count,
                'replaced': replace, 'known_rooms': sorted(self.store.rooms())}

    def handle_forget(self, body):
        stored = self.store.find(body.get('name'))
        if stored is None:
            return {'forgotten': None, 'error': f"no room called '{body.get('name')}'",
                    'known_rooms': sorted(self.store.rooms())}
        self.store.forget(stored)
        self._write_rooms_md()
        self.get_logger().info(f"Forgot room '{stored}'.")
        return {'forgotten': stored, 'known_rooms': sorted(self.store.rooms())}

    def handle_rooms(self):
        rooms = self.store.rooms()
        return {'rooms': rooms, 'known_rooms': sorted(rooms)}

    # --- vault mirror (best-effort) ------------------------------------------

    def _write_rooms_md(self):
        """Mirror the known-room names into the Obsidian vault.

        Lets the user (and the agent via vault_search) see what Alfie knows;
        a no-op if the vault directory is absent.
        """
        root = os.path.expanduser(self.vault_root or '')
        if not root or not os.path.isdir(root):
            return
        try:
            rooms = self.store.rooms()
            lines = ['---', 'kind: rooms', '---', '# Rooms Alfie knows', '']
            if rooms:
                for name in sorted(rooms):
                    lines.append(f'- {name} ({rooms[name]} view(s) learned)')
            else:
                lines.append('_(none taught yet)_')
            lines.append('')
            lines.append(
                f"_updated {datetime.now(timezone.utc).isoformat(timespec='seconds')}_")
            out_dir = os.path.join(root, 'alfie')
            os.makedirs(out_dir, exist_ok=True)
            with open(os.path.join(out_dir, 'rooms.md'), 'w') as f:
                f.write('\n'.join(lines) + '\n')
        except OSError as e:
            self.get_logger().warn(f'could not write rooms.md: {e}')

    # --- HTTP plumbing --------------------------------------------------------

    def _make_server(self):
        node = self
        routes = {'/capture': node.handle_capture, '/classify': node.handle_classify,
                  '/teach': node.handle_teach, '/forget': node.handle_forget}

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):  # silence default stderr logging
                pass

            def _send(self, code, obj):
                body = json.dumps(obj).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _read_json(self):
                length = int(self.headers.get('Content-Length') or 0)
                if not length:
                    return {}
                try:
                    data = json.loads(self.rfile.read(length) or b'{}')
                except (ValueError, TypeError):
                    return {}
                return data if isinstance(data, dict) else {}

            def do_GET(self):
                if self.path.rstrip('/') == '/rooms':
                    self._send(200, node.handle_rooms())
                else:
                    self._send(404, {'error': 'not found'})

            def do_POST(self):
                handler = routes.get(self.path.rstrip('/'))
                if handler is None:
                    self._send(404, {'error': 'not found'})
                    return
                try:
                    self._send(200, handler(self._read_json()))
                except Exception as e:  # never kill the worker on a bad request
                    node.get_logger().error(f'{self.path} failed: {e!r}')
                    self._send(500, {'error': f'{self.path} failed: {e}'})

        return ThreadingHTTPServer(('127.0.0.1', self.http_port), Handler)

    def destroy_node(self):
        try:
            self._httpd.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RoomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
