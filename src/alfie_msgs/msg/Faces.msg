# All faces currently tracked by alfie_face, in one camera frame.
std_msgs/Header header   # stamp + frame_id copied from the source image
string source_topic      # image topic the boxes refer to (the wide eye)
uint32 image_width
uint32 image_height
Face[] faces
