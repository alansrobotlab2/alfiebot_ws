# Changelog

## 0.10.0

- Alfie Status panel: is he OK and what is he doing, at a glance. A strip
  with the verdict, what he's doing and an E-STOP button; the open issues;
  cards for the agent, who drives each body part, GR00T, navigation, the
  Picos, the servos, back and base, the Jetson and the service groups; and an
  event log of what changed and what any node warned about. A short panel is
  the strip alone. Needs the alfie_bringup health_monitor (hw group) of the
  same change, and for every card the command_mux (`mux/state`),
  pico_link_monitor (`low/pico_links`) and agent (`agent/activity`) of it.

## 0.9.0

- Map Editor: a room can have several names, separated by commas ("family
  room, living room, den"). Alfie understands all of them and says the first,
  which is also the label on the map. A name two rooms share is refused, and
  says which. Needs the alfie_nav of the same change.

## 0.8.1

- Map Editor: the toolbar says which tools are for what. **Clean map** (Brush,
  Rect, Free / Wall / Soft / Raw, specks) and **Rooms & zones** (Select,
  Outline, Box, Room / No-go) are boxed and labelled, and the choices the
  current tool doesn't use are dimmed. Picking Free, Wall, ... while drawing
  rooms goes back to painting: it used to draw a room with Free lit up.
- Map Editor: the legend explains the tint of painted cells, rooms are never
  green (painted-free floor is), and a hint says what Outline and Box make.

## 0.8.0

- Map Editor: draws rooms and no-go zones. Outline (corner by corner) or Box,
  as a Room or a No-go zone; Select moves them, drags, adds and deletes
  corners; corners snap to a neighbour's. A side list names, deletes and
  measures them, sets where Alfie should stand in a room, and sends him there
  (Go, after a confirmation) or stops him. They share undo / redo, Save and
  Revert with the map edits but are saved on their own, so a zone added by
  voice meanwhile does not get in the way. Says when they were drawn on a map
  that has been rebuilt since, and when Nav2's mask lacks a saved zone.
- Map Editor: shows whether Alfie knows where he is (/alfie/nav/localization),
  with a button to have him check; Go is off while he doesn't.
- Map Editor: the view refits while nobody has zoomed or panned.
- Needs the alfie_nav of the same change; with an older one the map edits still
  work and the room tools are off.

## 0.7.0

- Map Editor panel: cleans the Nav2 planning map by hand. Shows RTAB-Map's
  grid (/alfie/nav/map) raw, cleaned or as a diff on a 2D canvas (pan, zoom,
  no WebGL), with brush and rectangle tools for free / wall / soft / raw, a
  speck-filter size with a live preview of what it removes, undo / redo, save
  and revert, the robot's pose and the keepout zones (read-only). The preview
  is the map_filter node's own algorithm, and the panel warns if what the node
  published differs from it. Talks to map_filter (alfie_nav, in nav_helpers)
  over the bridge on /alfie/nav/map_editor/{state,request,reply,pose}; needs
  the alfie_nav of the same change.

## 0.6.1

- Gesture Editor: the 3D robot takes the URDF colours as sRGB, as Foxglove's
  3D panel does, so it is dark grey again instead of washed out to pale grey;
  the live-pose overlay gets its own light tint so it still shows against the
  dark background.

## 0.6.0

- Alfie Services panel: every alfie@<group> bringup service with state, since,
  CPU, memory, restarts and boot; start / stop / restart a group or restart
  everything (with a confirmation that says what it does), and its recent log.
  Talks to the new service_manager node (alfie_bringup, foxglove group) over
  the bridge; nothing to configure.
- Servo Tool, Gesture Editor, Episode Manager: their hints now point at the
  backends' services (alfie@servotool, alfie@gesture_editor,
  alfie@episode_manager) instead of `ros2 run`.

## 0.5.0

- Gesture Editor panel: authors the gesture clips of alfie_gestures against
  the gesture_editor node's HTTP API and state stream: clip library, 3D view
  from the URDF meshes (three.js), timeline, key values, joint curves, the
  node's limit / speed / collision checks, and play / pose / limp on the robot
  under the node's take-control and deadman. Finds the node through
  /alfie/gesture_editor/urls or the bridge address, like the others. Needs the
  gesture_editor of the same change (allowed_origins, URL advertising) and the
  /gestures/ route in systemd/foxglove-proxy.conf.
- Servo Tool panel: now servotool's only front end; the node no longer serves
  its own page.

## 0.4.0

- Episode Manager: recording sessions and the task registry. Start, switch and
  close sessions; set what the next recordings are (task by ID from the
  registry, source, correction round, operator, surface); relabel by task ID;
  rate episodes (ok / marginal / bad), tag why a correction was taken over, add
  notes. A closed session is read-only. Needs the alfie_gr00t episode manager
  and data recorder of the same change.
- Episode Manager: record first, tag later. Convert takes every new bag; one
  recorded without a task becomes an unlabelled episode. An Unlabelled filter
  lists them, and the task picker tags them: type a task number or a few
  words, Enter. The number keys 1-9 no longer tag; T focuses the picker.
- Episode Manager: an episode copied in from an older dataset shows which
  dataset and episode number it was.
- Episode Manager: what training does with an episode. The quality buttons say
  what each rating means for training; an episode held out by the newest
  training build is marked `h`; an episode of a closed session can be left out
  of future builds with a reason ("Exclude from training") and brought back.
- Episode Manager: sessions of an earlier day that were never closed are marked
  in the session list, since only closed sessions are trained on. The close
  dialog says so. Surface offers the ones already used. The stats reminders
  are gone: stats belong to a training build.

## 0.3.0

- Servo Tool panel: a port of the servotool web UI (alfie_tools), talking to
  the servotool node's HTTP API and state stream. Finds the node through
  /alfie/servotool/urls or the bridge address, like the Episode Manager.

## 0.2.0

- AlfieVR panel: the alfie_vr web UI (https://<robot>:8443/) in an iframe,
  pointed at the robot Foxglove is connected to.
- Robot lookup (ds.url, /alfie/episode_manager/urls) shared by both panels.

## 0.1.2

- Episode Manager: find the server through the bridge. The node advertises
  its URLs on /alfie/episode_manager/urls, which the panel subscribes to; the
  desktop app has no ds.url for 0.1.1's lookup to read.

## 0.1.1

- Episode Manager: with no Server URL set, use the robot Foxglove is connected
  to (ws://<robot>:8765 -> http://<robot>:7880, wss://<robot>:8082 ->
  https://<robot>:8082/episodes).

## 0.1.0

- Episode Manager panel: a port of the alfie_gr00t episode manager web UI,
  talking to the episode_manager node's HTTP API.
