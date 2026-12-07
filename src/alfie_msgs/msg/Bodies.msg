# All people tracked by body_node in one camera frame.
std_msgs/Header header   # stamp + frame_id of the source image
string source_topic
uint32 image_width
uint32 image_height
Body[] bodies
