# One person seen whole by alfie_senses' body_node (NanoOWL "a person", ViTPose
# keypoints, DINOv2 appearance), with a track id that persists while they stay
# in view, from the front or the back.
uint32 track_id
string name          # from a recognized face inside the box (kept by the
                     # track when they turn away); '' = not known
float32 score        # detection confidence, 0.0 .. 1.0

# Bounding box in normalized coordinates (0.0 .. 1.0) of the image named by
# Bodies.source_topic, corner format, origin at the top-left.
float32 x0
float32 y0
float32 x1
float32 y1

# 17 COCO keypoints (nose, eyes, ears, shoulders, elbows, wrists, hips, knees,
# ankles), normalized like the box; confidence 0 = not seen.
float32[17] kx
float32[17] ky
float32[17] kconf

# Where they stand, from depth: map frame when localized (frame 'map'), else
# odom. has_position false when depth had nothing.
bool has_position
string frame_id
float32 x
float32 y
float32 distance     # m from the camera

# Gestures (from the keypoints, smoothed over the last frames).
bool pointing        # an arm held straight out
float32 point_x      # where the pointing arm's line meets the floor (frame_id)
float32 point_y
bool point_valid
bool waving          # a hand above the shoulder, moving side to side
bool lying           # torso near horizontal / close to the floor
