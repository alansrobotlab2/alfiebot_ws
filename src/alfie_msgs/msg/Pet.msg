# One animal seen by alfie_face's pet_node (NanoOWL detection, DINOv2
# recognition), with a track id that persists while it stays in view.
uint32 track_id
string name          # recognized pet; '' = unknown, or not yet recognized
string species       # what the detector matched, e.g. 'dog'
float32 match_score  # cosine similarity behind `name` (best match when unknown)
float32 score        # detection confidence, 0.0 .. 1.0

# Bounding box in normalized coordinates (0.0 .. 1.0) of the image named by
# Pets.source_topic, corner format, origin at the top-left.
float32 x0
float32 y0
float32 x1
float32 y1
