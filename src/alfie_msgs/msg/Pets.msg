# All animals currently tracked by alfie_face's pet_node, in one camera frame.
std_msgs/Header header   # stamp + frame_id copied from the source image
string source_topic      # image topic the boxes refer to (the wide eye)
Pet[] pets
