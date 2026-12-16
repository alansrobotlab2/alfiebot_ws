# Stereo calibration (F1)

Intrinsics/extrinsics for the ELP H120 eyes, one pair of YAMLs per stream:
`left_full.yaml` / `right_full.yaml` for the 800x582 `left_full` / `right_full`
streams (what the depth pipeline, `alfie_depth`, uses by default), and
`left.yaml` / `right.yaml` for the 352x256 `left_wide` / `right_wide` streams.
The GStreamer camera node ships a *fabricated* CameraInfo (fx = width); these
replace it.

## Important

- **Calibrate the stream the pipeline runs on.** `stereo_calibrate` takes the
  800x582 full streams by default (`stream:=full`, writes `*_full.yaml`);
  `-p stream:=wide` calibrates the 352x256 GR00T streams (writes `left.yaml` /
  `right.yaml`). If the camera node's output size changes, recalibrate.
- The eyes are swapped in the raw sensor frame; the camera node already de-swaps
  them, so calibrate the published topics, not the raw device.

## Camera mode (2026-12-11)

Bringup captures the camera's 3200x1200 mode and the camera node shrinks each
1600x1164 eye 2x to the 800x582 `*_full` streams (`full_width`/`full_height`).
`left_full.yaml` / `right_full.yaml` are a chessboard calibration of those
streams in this mode (session 20261211-162458, commit 07fdb88: baseline
59.70 mm, held-out row misalignment 0.186 px, RMS 0.312).

Before it, the 1600x600-mode calibration (kept as `*_full.1600x600.yaml`) was
used with each eye's measured mode offset folded into the optical centre and
the rectified centre (`P` cy) moved 21.5 px down. With the old cy the
rectified images asked for rows below the bottom of the new images: a black
crescent along the bottom, which Fast-FoundationStereo turned into depth of 5
to 30 cm (obstacles in the grid between the camera and the floor). If depth
shows points just below the camera again, check the rectified images for
black edges first.

`left.yaml` / `right.yaml` (the 352x256 wide streams, used by
`depth.launch.py stream:=wide` and by the camera group's `stereo_camera_info_pub`,
which publishes them on `stereo_camera/{left,right}/camera_info`) are still from the 1600x600 mode,
whose wide view sits about 8 px lower; recalibrate before using that stream.

## Procedure (headless)

1. Print `chessboard_letter.pdf` on US Letter at **100% / Actual size** (made by
   `alfie_depth/scripts/make_chessboard.py`: 9x6 squares, 27 mm, 8x5 inner corners).
   Glue it FLAT to something stiff.
2. Measure the printed pattern with calipers or a good ruler, outer edge to outer
   edge (nominal 243 x 162 mm). Depth scales with it. The only check that can catch a
   wrong measurement is the comparison with the URDF's baseline (step 4).
3. With bringup running:

   ```bash
   ros2 run alfie_depth stereo_calibrate --ros-args \
     -p board_width_mm:=243.0 -p board_height_mm:=162.0 -p hold_head:=true
   ```

   Alfie says where to put the board and how to get there from where it is
   ("about 2 board widths up and to my left"; left and right are his). Hold
   still; each accepted view is counted aloud, and one that did not count
   towards the request is told why ("that was about 10 degrees, I need 20 or
   more"). If nothing is being accepted he says the reason: the board is
   leaving his view, tilted too far, moving, or a view he already has.
   The order is: every part of his view, four tilts, close up, far back.
   The whole pattern must be visible to both eyes.

   Distances are from his eyes to the board, and he says each one: about
   40 cm for the parts of his view and the tilts (elbows bent, not at arm's
   length), 25 cm for the close-ups, 75 cm for the far views. A board beyond
   60 cm (90 cm once the far views are asked for) is not taken, and he says
   how much closer to come ("come about 60 centimetres closer, to about 40
   centimetres from my eyes"). At 40 cm a square is 20 px wide in the full
   eyes; the 2026-12-06 session was held at about 1 m (8 px squares) because
   nothing asked for less.
   Live view: `/alfie/depth/stereo_calibrate/preview/compressed` in Foxglove.
   `~/undo` and `~/solve` (std_srvs/Trigger) drop the last view / solve early.
4. It solves (about a minute), prints the checks and, if all pass, writes the YAMLs here (old
   ones kept with a timestamp, `<name>.<YYYYMMDD-HHMMSS>.bak`). Limits: at least 20 usable views, stereo RMS 0.5 px, held-out row
   misalignment 0.4 px (pixel limits are 352-wide pixels, scaled up for the full
   eyes), held-out scale 1.5%, baseline 30-150 mm, boards reaching 60% of the image
   and the rectified focal length within 6% between halves of the views (a fit
   from boards in the middle only looks perfect and is wrong at the edges), and the
   baseline within 2.5% of the URDF's (59.2 mm from the CAD: the distance between
   `left_camera_optical_frame` and `right_camera_optical_frame`). The last one fails
   when the board size is wrong (the nominal size typed for a print that is not
   exactly 100%), which no other check notices because it only rescales everything.
   If the CAD itself is in doubt, `-p cad_baseline_check:=false` skips it.
5. `colcon build --packages-select alfie_bringup` (the YAMLs are read from install/).
   Depth comes from the calibrated baseline in `right.yaml` (`P[0,3] = -fx * baseline`);
   the URDF only places the frames, so it is not edited.

Pairs are saved in `data/stereo_calibration/<session>/`; re-solve one with
`ros2 run alfie_depth stereo_calibrate --solve <session dir>` (add `--no-cad-check`
to skip the URDF baseline check).
