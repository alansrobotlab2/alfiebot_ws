# Stereo calibration (F1)

Intrinsics/extrinsics for the ELP H120 `left_wide` / `right_wide` streams, as
`left.yaml` / `right.yaml` in this directory. The GStreamer camera node ships a
*fabricated* CameraInfo (fx = width); the depth pipeline (`alfie_depth`) uses these.

## Important

- **Calibrate at the resolution the pipeline runs at: 352x256** (what bringup and
  GR00T use). If the camera node's output size changes, recalibrate.
- The eyes are swapped in the raw sensor frame; the camera node already de-swaps
  them, so calibrate the published topics, not the raw device.

## Procedure (headless)

1. Print `chessboard_letter.pdf` on US Letter at **100% / Actual size** (made by
   `alfie_depth/scripts/make_chessboard.py`: 9x6 squares, 27 mm, 8x5 inner corners).
   Glue it FLAT to something stiff.
2. Measure the printed pattern with calipers or a good ruler, outer edge to outer
   edge (nominal 243 x 162 mm). The checks cannot catch a wrong measurement: depth
   scales with it.
3. With bringup running:

   ```bash
   ros2 run alfie_depth stereo_calibrate --ros-args \
     -p board_width_mm:=243.0 -p board_height_mm:=162.0 -p hold_head:=true
   ```

   Alfie says where to put the board (from his point of view). Hold still; each
   accepted view is counted aloud. The whole pattern must be visible to both eyes.
   Live view: `/alfie/depth/stereo_calibrate/preview/compressed` in Foxglove.
   `~/undo` and `~/solve` (std_srvs/Trigger) drop the last view / solve early.
4. It solves (about a minute), prints the checks and, if all pass, writes the YAMLs here (old
   ones kept as `.bak`). Limits: stereo RMS 0.5 px, held-out row misalignment 0.4 px,
   held-out scale 1.5%, baseline 30-150 mm, boards reaching 60% of the image (a fit
   from boards in the middle only looks perfect and is wrong at the edges).
5. `colcon build --packages-select alfie_bringup` (the YAMLs are read from install/),
   and set the baseline in `alfie_urdf/urdf/alfiebot.urdf` (optical frames, +/- half).

Pairs are saved in `data/stereo_calibration/<session>/`; re-solve one with
`ros2 run alfie_depth stereo_calibrate --solve <session dir>`.
