# One face seen by alfie_face (YuNet detection, SFace recognition), with a
# track id that persists while the face stays in view.
uint32 track_id
string name          # recognized person; '' = unknown, or not yet seen clearly
                     # enough (large / frontal) to recognize
float32 match_score  # cosine similarity behind `name` (best match when unknown);
                     # 0.0 = no recognition attempt yet for this track
float32 score        # detection confidence, 0.0 .. 1.0
float32 facing       # how squarely the face points at the camera, from its
                     # landmarks (smoothed per track): 1.0 = straight at Alfie,
                     # 0.0 = side-on or turned away

# Bounding box in normalized coordinates (0.0 .. 1.0) of the image named by
# Faces.source_topic, corner format, origin at the top-left.
float32 x0
float32 y0
float32 x1
float32 y1
