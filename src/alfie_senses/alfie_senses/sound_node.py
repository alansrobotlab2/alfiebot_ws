#!/usr/bin/env python3
"""
sound_node: household sounds (doorbell, knocking, barking, smoke alarm,
breaking glass, a baby crying, ...) from the reSpeaker, with a direction.

Every ``hop_s`` (1 s) the last ``window_s`` (3 s) of ``audio_frames`` (16 kHz)
go through AST (Audio Spectrogram Transformer, AudioSet's 527 classes, fp16 on
the GPU, ~25 ms; its 10 s input is padded). sound_events.EventGate turns the
scores into events (thresholds, repeats, cooldowns). An event's direction is
the reSpeaker DOA if it moved during the sound (the XVF3800 holds its last
estimate between sounds), made body-relative with the head yaw.

Silent while Alfie speaks (``speaking``) and for 1 s after. Publishes
``sound_events`` (alfie_msgs/SoundEvent). Needs
``ros2 run alfie_senses fetch_models`` once.
"""
import collections
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from alfie_msgs.msg import AudioFrame, Doa, HeadState, SoundEvent, Speaking
from alfie_senses import models
from alfie_senses import sound_events as se

RATE = 16000


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SoundNode(Node):
    def __init__(self):
        super().__init__('sound_node')
        p = self.declare_parameter
        self.window = float(p('window_s', 3.0).value)
        hop = float(p('hop_s', 1.0).value)
        # The reSpeaker DOA, as idle_behavior's calibration (doa_calibrate):
        # head-relative bearing = sign * (angle - offset); the servo yaw maps to
        # body bearing with head_yaw_sign (alfie_agent head_motion.YAW_SIGN).
        self.doa_sign = float(p('doa_sign', -1.0).value)
        self.doa_offset = math.radians(float(p('doa_offset_deg', 180.0).value))
        self.head_yaw_sign = float(p('head_yaw_sign', -1.0).value)
        self.verbose = bool(p('verbose', False).value)
        self._audio = collections.deque(maxlen=int(self.window * RATE / 512) + 1)
        self._doa = collections.deque(maxlen=200)      # (monotonic, angle deg)
        self._head_yaw = 0.0
        self._quiet_until = 0.0
        self._lock = threading.Lock()
        self.model = None
        if models.missing('ast'):
            self.get_logger().error('AST missing (run `ros2 run alfie_senses fetch_models` '
                                    'once while online): no sound events.')
        else:
            self._load()
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(AudioFrame, 'audio_frames', self._on_audio, qos)
        self.create_subscription(Doa, 'respeaker/doa', self._on_doa, qos)
        self.create_subscription(HeadState, '/alfie/low/headstate', self._on_head, qos)
        self.create_subscription(Speaking, 'speaking', self._on_speaking, qos)
        self.pub = self.create_publisher(SoundEvent, 'sound_events', 10)
        if self.model is not None:
            self.create_timer(hop, self._classify)
            self.get_logger().info(f'sound events: {", ".join(self.gate.index)} '
                                   f'every {hop:.1f} s over {self.window:.0f} s of audio')

    def _load(self):
        import json

        import torch
        from transformers import ASTFeatureExtractor, ASTForAudioClassification
        d = models.model_dir('ast')
        self._torch = torch
        self.fe = ASTFeatureExtractor.from_pretrained(d, local_files_only=True)
        self.model = ASTForAudioClassification.from_pretrained(
            d, local_files_only=True, dtype=torch.float16).to('cuda').eval()
        with open(f'{d}/config.json') as f:
            id2label = json.load(f)['id2label']
        self.labels = dict(id2label, **{str(se.ALARM_INDEX): se.ALARM_TONE})
        self.beep = next(int(k) for k, v in id2label.items() if v == 'Beep, bleep')
        self.gate = se.EventGate(se.class_index(id2label))

    # --- inputs -------------------------------------------------------------------

    def _on_audio(self, msg):
        self._audio.append(np.asarray(msg.audioframe, np.int16))

    def _on_doa(self, msg):
        self._doa.append((time.monotonic(), int(msg.angle)))

    def _on_head(self, msg):
        self._head_yaw = float(msg.servos[0].current_location)

    def _on_speaking(self, msg):
        if msg.is_speaking:
            self._quiet_until = math.inf
        else:
            self._quiet_until = time.monotonic() + 1.0

    # --- classify -----------------------------------------------------------------

    def _classify(self):
        now = time.monotonic()
        if now < self._quiet_until or len(self._audio) < self._audio.maxlen // 2:
            return
        wav = np.concatenate(list(self._audio)).astype(np.float32) / 32768.0
        torch = self._torch
        feats = self.fe(wav, sampling_rate=RATE, return_tensors='pt')['input_values']
        with torch.inference_mode():
            logits = self.model(input_values=feats.to('cuda', torch.float16)).logits[0]
        scores = se.with_alarm_tone(torch.sigmoid(logits.float()).cpu().numpy(), wav, self.beep)
        if self.verbose:
            top = np.argsort(scores)[-3:][::-1]
            self.get_logger().info(' '.join(f'{self.labels[str(i)]}:{scores[i]:.2f}' for i in top))
        for ev, cls, score in self.gate.update(scores):
            self._publish(ev, cls, score, now)

    def _bearing(self, now):
        """Body-relative bearing from a DOA that changed during the window."""
        recent = [a for t, a in self._doa if now - t <= self.window]
        before = [a for t, a in self._doa if now - t > self.window]
        if not recent or (before and all(a == before[-1] for a in recent)):
            return None
        rads = np.radians(recent)
        ang = math.degrees(math.atan2(np.sin(rads).mean(), np.cos(rads).mean()))
        rel = _wrap(self.doa_sign * (math.radians(ang) - self.doa_offset))
        return _wrap(rel + self.head_yaw_sign * self._head_yaw)

    def _publish(self, ev, cls, score, now):
        msg = SoundEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.label, msg.audioset, msg.score = ev, cls, float(score)
        b = self._bearing(now)
        if b is not None:
            msg.has_bearing, msg.bearing = True, float(b)
        self.pub.publish(msg)
        self.get_logger().warn(f'heard {ev} ({cls} {score:.2f})'
                               + (f' at {math.degrees(b):+.0f} deg' if b is not None else ''))


def main(args=None):
    rclpy.init(args=args)
    node = SoundNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
