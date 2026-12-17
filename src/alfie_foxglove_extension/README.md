# alfie_foxglove_extension

Custom Foxglove panels for Alfie, packaged as one Foxglove extension.

| Panel | Backend |
|---|---|
| Episode Manager | `alfie_gr00t` episode manager node (HTTP API) |
| AlfieVR | `alfie_vr` web UI served by `alfie_teleop_vr` (HTTPS, port 8443) |
| Servo Tool | `alfie_tools` servotool node (HTTP API + SSE, port 7870) |
| Gesture Editor | `alfie_gestures` gesture_editor node (HTTP API + SSE, port 7890) |
| Alfie Services | `alfie_bringup` service_manager node (topics over the Foxglove bridge) |
| Map Editor | `alfie_nav` map_filter node, in nav_helpers (topics over the Foxglove bridge) |
| Alfie Status | `alfie_bringup` health_monitor node, in hw (a topic over the Foxglove bridge) |

Servo Tool and Gesture Editor are the only front ends of their nodes: the
nodes serve an API and no page of their own. The episode manager, servotool
and the gesture editor each run as a user service (`alfie@episode_manager`,
`alfie@servotool`, `alfie@gesture_editor`; systemd/README.md), and servotool
and the editor sleep until a panel connects.

## Build

Needs Node.js 18+ and npm (not part of the ROS install). On the robot, Node is
unpacked in `~/.local/node` and is not on `PATH` by default:

```bash
export PATH=$HOME/.local/node/bin:$PATH    # on the robot
npm install
npm run build          # compile to dist/
npm run package        # -> alfie.alfie-foxglove-extension-<version>.foxe
npm run lint
```

`colcon build` does not run npm. It installs whatever `.foxe` is in this folder
to `share/alfie_foxglove_extension/extensions/`, so run `npm run package`
before `colcon build`.

Bump `version` in `package.json` (and add a `CHANGELOG.md` entry) when you ship
a change so Foxglove replaces the installed copy, and delete the previous
`.foxe` from this folder (`*.foxe` is gitignored, so it is never committed).

The panels that call the robot's web services through nginx (Episode Manager,
Servo Tool and Gesture Editor from the web app) need the current `systemd/foxglove-proxy.conf`
installed on the robot; see `systemd/FOXGLOVE-PROXY.md`.

## Install

The extension lives in the Foxglove app, not on the robot: connecting to
`foxglove_bridge` does not install it. On each machine, either

- drag the `.foxe` onto the Foxglove window (desktop or web app), or
- run `npm run local-install` there (desktop app only; copies into
  `~/.foxglove-studio/extensions/`).

## Episode Manager panel

The front end for recording and reviewing GR00T episodes: sessions, the
recording context (task, source, correction round, operator), conversion,
synced playback, labelling and quality review. It talks to the episode manager
node's HTTP API; see `alfie_gr00t/DATA_COLLECTION.md` for the workflow. The
node's own web page (`alfie_gr00t/episode_manager/web`) uses the same API but
only switches datasets, converts, plays, relabels and deletes.

1. The node runs as the `alfie@episode_manager` service (Alfie Services panel,
   or `alfie start episode_manager`); by hand, with that service stopped:
   `ros2 run alfie_gr00t episode_manager`.
2. Add the **Episode Manager** panel. With **Server URL** left empty it finds
   the node through the robot Foxglove is connected to:
   - The node advertises its URLs on `/alfie/episode_manager/urls`
     (`std_msgs/String`, JSON `{"urls": [...]}`, latched), and the panel
     subscribes over the bridge. Works in the desktop and web apps.
   - The web app also has the bridge address in its page URL (`ds.url`), which
     the panel uses first: `ws://<robot>:8765` -> `http://<robot>:7880`,
     `wss://<robot>:8082` -> `https://<robot>:8082/episodes`.
   - From the web app (an HTTPS page) the panel always uses the nginx route,
     `https://<robot>:8082/episodes` (`systemd/foxglove-proxy.conf`), since it
     can't call plain HTTP; accept the robot's certificate once at
     `https://<robot>:8082/health`. The desktop app rejects that self-signed
     certificate (`ERR_CERT_AUTHORITY_INVALID`), so it uses `http://<robot>:7880`.

   Set **Server URL** in the panel settings to override it.
3. The node only answers cross-origin calls from its `allowed_origins`
   parameter (default `https://app.foxglove.dev`). It logs each origin it
   refuses once; if the panel can't connect, add the origin from that log line.

Keys while the panel has focus, taking precedence over Foxglove's own: J / K
(or Down / Up) next / previous episode, Space play / pause, Left / Right step a
frame (Shift: a second), Home back to the start, L loop, Del delete, T or / the
task picker.

## Servo Tool panel

The front end of the servotool node (`alfie_tools/servotool`): pick a servo,
command its joint, read and edit its register map, plus the eyes and back.
The node keeps every safety rule (take / release per subsystem, the heartbeat
deadman, clamping to URDF limits).

1. servotool runs as the `alfie@servotool` service (start it in the Alfie
   Services panel or with `alfie start servotool`). It sleeps until a panel
   connects: no subscriptions, timers or register polling until then, and
   again 30 s after the last panel leaves.
2. Add the **Servo Tool** panel. With **Server URL** left empty it finds the
   node the same way the Episode Manager does: the node advertises its URLs on
   `/alfie/servotool/urls` (latched), and the web app's `ds.url` maps
   `ws://<robot>:8765` -> `http://<robot>:7870` and
   `wss://<robot>:8082` -> `https://<robot>:8082/servotool`
   (`systemd/foxglove-proxy.conf`; from the HTTPS web app the panel always goes
   through that route).
3. Cross-origin calls are allowed only from the node's `allowed_origins`
   parameter (default `https://app.foxglove.dev`); refused origins are logged
   once.

Holding control needs the panel to keep heartbeating. If Foxglove is hidden
long enough for the browser to throttle its timers, or the panel is closed,
the node releases everything after `control_timeout` (1.5 s) - and a released
arm goes limp.

## Gesture Editor panel

The editor for Alfie's gesture clips (`alfie_gestures`, see its README): the
clip library, a 3D view of Alfie built from the URDF meshes (three.js, posed
at the playhead, a faint copy showing the live robot), a timeline with one
lane per track (arms, head, back, eyes), the selected key's joint values and
the joint curves. Every edit is planned and checked by the node with the same
code the gesture node plays clips with; limits, speeds and collisions show as
bands on the timeline, and collisions turn the links red in the 3D view.
Saving writes the clip into the library on the robot, where the gesture node
picks it up on its next play.

1. The editor runs as the `alfie@gesture_editor` service (Alfie Services
   panel, or `alfie start gesture_editor`). Like servotool it sleeps until a
   panel connects and 30 s after the last one leaves.
2. Add the **Gesture Editor** panel. With **Server URL** left empty it finds
   the node like the others: `/alfie/gesture_editor/urls` (latched), or the
   web app's `ds.url`: `ws://<robot>:8765` -> `http://<robot>:7890`,
   `wss://<robot>:8082` -> `https://<robot>:8082/gestures`
   (`systemd/foxglove-proxy.conf`).
3. Cross-origin calls are allowed only from the node's `allowed_origins`
   parameter (default `https://app.foxglove.dev`); a refused origin is logged
   once, add it there (the desktop app's, for one).

On the robot, after **Take control** (mux source `editor`, priority 105: above
VR, below servotool): Play on robot (from the live pose, ending at rest), Pose
at playhead / Pose robot (move there and hold), Stop, Limp left / right (to pose an
arm by hand, then **From robot**), Release (to rest, then limp), E-STOP. The
same deadman as Servo Tool: if the panel stops heartbeating for
`control_timeout` (1.5 s) the node releases, which sends the arms to rest and
then lets them go limp.

Keys while the panel has focus: Space play / pause, Del delete the key,
Ctrl+Z / Ctrl+Shift+Z undo / redo, Ctrl+C / Ctrl+V copy / paste a key's
values, Ctrl+S save, arrows step the playhead (0.05 s), Home back to the
start. A browser without WebGL shows
everything but the 3D view.

## Alfie Services panel

Alfie's bringup services (the `alfie@<group>` user services of
systemd/README.md), what the `alfie` command does on the robot: every group
with its state, how long it's been in it, CPU (percent of one core) and
memory, how often systemd restarted it, and whether it starts at boot. Start,
stop and restart a group, or restart everything; Log shows the group's last 80
journal lines, refreshed every 4 s while open.

There's nothing to configure: the backend, `service_manager`, runs in the
`foxglove` group next to the bridge and talks over it on
`/alfie/services/status` (latched, every 2 s), `/alfie/services/request` and
`/alfie/services/reply` (std_msgs/String, JSON). The bridge must allow client
publishing (it does, `clientPublish`). Group names and descriptions come from
the robot's `alfie` command and systemd/README.md.

Stops and restarts ask first, with what they do beyond the obvious (`init`
moves the arms and back, `hw` drops the boards for a few seconds, `foxglove`
disconnects the panel until it reconnects). Stopping `foxglove`, or
everything, isn't offered: it would cut the panel off. Use `alfie` in a shell
for those.

## Alfie Status panel

Is Alfie OK, and what is he doing? The strip at the top gives the verdict
(green, amber, red), the worst problem or what he's doing ("bring a soda:
walking to the kitchen", "VR teleop", "Idle"), the room, power draw, Wi-Fi
and an **E-STOP** button. Below it are the open issues and a card for each
part of him: the agent (task, plan, watches, timers, what he heard and said),
which mux source drives each body part, GR00T, navigation, the five Picos
(how long since each last spoke, USB resets), every servo's temperature
(lit: torque on; hover for voltage, load, position and status bits), the back
and base, the Jetson (memory is what the kernel can give, MemAvailable) and
the service groups. The event log keeps what changed lately: state
transitions and every WARN/ERROR any node logged, repeats folded into one
line. Make the panel short (under 150 px) and it shows the strip alone, with
the open issues as chips: a status bar for any layout.

Everything comes from one latched topic, `/alfie/status` (std_msgs/String,
JSON, 1 Hz), from `health_monitor` in the `hw` group, so there is nothing to
configure. A card whose service group is stopped says so and raises nothing:
groups like nav and GR00T are stopped on purpose. Silence from a group that
runs is an issue. If `/alfie/status` stops, the panel greys out and says how
long it has been.

E-STOP publishes `/alfie/estop` (std_msgs/Empty), command_mux's latched stop:
the arms and head go limp, the base stops, the back holds. It doesn't ask
first. The panel has no reset: press the reSpeaker button (it holds its own
stop, so it's the one that clears it), ask Alfie, or use the Gesture Editor
panel. If the robot doesn't confirm the stop within 2 s, the strip says so.

## Map Editor panel

Cleans the map Nav2's global planner uses (alfie_nav README, "Map editor"):
RTAB-Map's 2D grid with the speck filter and hand edits that the map_filter
node applies before republishing it as `/alfie/nav/map_planning`. Nothing to
configure: map_filter runs inside `nav_helpers` whenever Nav2 does
(`alfie@nav`), and everything goes over the bridge as topics, like Alfie
Services (`clientPublish` must be on; it is).

- **Views**: Raw (RTAB-Map's grid; red = what the speck filter would remove),
  Cleaned (what the planner will get; edited cells tinted when **Edits** is
  on), Diff (red removed, blue added wall, orange soft, teal unknown made free).
- **Clean map** (toolbar): Brush (size in cells) and Rect, painting **Free** (erase),
  **Wall** (lethal), **Soft** (furniture: a cost the planner avoids when
  there is room) or **Raw** (back to RTAB-Map's value, speck filter undone:
  keep a real chair leg). Later strokes win.
- **Specks ≤ N**: occupied blobs of at most N cells become free (0 = off);
  shows how many blobs and cells that removes.
- **Undo / Redo / Revert / Save**: nothing reaches the robot until Save, which
  writes `~/alfie_maps/<map>.mapedits.json` and republishes the planning map at
  once. If the file changed on the robot meanwhile, the panel says so and the
  save is refused; Revert loads it.
- The robot is the green arrow (`/alfie/nav/map_editor/pose`, grey when stale).
  A red banner means the published planning map differs from the preview, or
  the node suspended the edits because the map was rebuilt.

With the **Rooms & zones** part of the toolbar it also draws the **rooms** and **no-go zones** (alfie_nav README, "Rooms and
no-go zones"):

- Outline and Box make rooms and zones only: to erase a phantom, use Free with
  Brush or Rect. Choices the current tool doesn't use are dimmed; picking a
  paint (Free, Wall, ...) goes back to painting.
- Pick **Room** or **No-go**, then **Outline** (click the corners; click the
  first again, double-click or press Enter to finish; Shift keeps a side
  straight; Backspace takes one back) or **Box** (drag). Corners snap to those
  of a neighbour. Type the room's name straight away: it is what you call it
  when you talk to Alfie, so use the names alfie_room was taught. A room can
  have several, separated by commas ("family room, living room, den"): Alfie
  understands all of them and says the first.
- **Select**: drag an outline to move it, a corner to reshape it, the dot in
  the middle of a side to add a corner. Delete removes the picked corner, or
  the whole area. Rooms may overlap; the smallest one at a point counts.
- In the list: **Go** sends him to the saved room (he starts driving once you
  confirm), **Stop** cancels where he is going, **Set spot** chooses where he
  stands and which way he faces. Without a spot he stops about a metre in
  from where he enters, clear of furniture and zones. If he gets stuck he stops
  trying after a minute; a banner says so unless he is in the room by then.
- **Save** writes `<map>.rooms.json` and `<map>.keepout.json` beside the map;
  zones are in force within a second or two. A banner says so if Nav2's mask
  does not have a saved zone. Unsaved zones stop nobody.
- The line above the list is the localizer's: whether he knows where he is.
  **Check position** has him compare what he sees with the map; he may look all
  the way round. Go is off while he is lost, carried or looking.

Mouse: wheel zooms about the cursor, middle/right drag (or Space + drag, or the
Pan tool) pans. Keys while the panel has focus: B brush, R rect, H pan, 1-4
free / wall / soft / raw, [ ] brush size, S select, O outline, X box, N room /
no-go, Del delete, V cycle views, F fit, K show rooms, Ctrl+Z / Ctrl+Shift+Z
undo / redo, Ctrl+S save, Esc cancel.

The global costmap's static layer reads `/alfie/nav/map_planning`, so a save
counts for the next plan. Live obstacles (nvblox) are not in this map and can't
be erased here.

## AlfieVR panel

The AlfieVR web UI (stereo preview, robot viewer, ROS logs) in an iframe, at
`https://<robot>:8443/` for the robot Foxglove is connected to (found the same
way as the Episode Manager; override with **Page URL** in the panel settings).

The page, and the connections it opens itself (VR websocket on 8442, the bridge
through nginx on 8082), all use the robot's self-signed certificate
(`src/alfie_vr/alfie_vr/cert.pem`, a CA certificate covering the robot's IPs).
An iframe can't show the browser's "proceed anyway" page, and the desktop app
never does, so until the certificate is trusted the panel stays blank. Import
`cert.pem` once as a trusted root CA on the computer running Foxglove:

- macOS: open it in Keychain Access, add to System, set "Always Trust".
- Windows: `certutil -addstore -f Root cert.pem` (admin prompt).
- Linux (Chrome/Electron use the NSS store):
  `certutil -d sql:$HOME/.pki/nssdb -A -t "C,," -n alfie -i cert.pem`

Restart Foxglove afterwards. This also makes the Episode Manager's HTTPS route
(`https://<robot>:8082/episodes`) work from the desktop app.
