# A household sound recognized by alfie_senses' sound_node (AST on AudioSet).
std_msgs/Header header
string label         # Alfie's event name: doorbell, knock, dog_bark, smoke_alarm,
                     # glass_break, baby_cry, ...
string audioset      # the AudioSet class behind it, e.g. 'Smoke detector, smoke alarm'
float32 score        # 0.0 .. 1.0 (sigmoid)
bool has_bearing
float32 bearing      # rad, CCW+, relative to the BODY (head yaw added), from the
                     # reSpeaker DOA during the sound
