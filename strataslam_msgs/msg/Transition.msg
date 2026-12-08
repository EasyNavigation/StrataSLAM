# A floor transition of the map, published on /strataslam/transitions when it is recorded: with the first
# keyframe on the floor reached. Latched: a subscriber that starts later receives the transitions so far.
std_msgs/Header header                   # stamp: that first keyframe; frame_id: the frame the floors are placed in
                                         # (empty with output.publish_tf false: that frame is another node's)
uint32 index                             # position in the map's list of transitions, from 0
string type                              # stairs | ramp | elevator | aerial | unknown
int32 from_floor
int32 to_floor
bool has_delta_z
float64 delta_z                          # m, the height change measured (if has_delta_z)
bool continuous_tracking                 # the odometry followed the robot through it
geometry_msgs/PointStamped departure     # the last keyframe before it, in its floor's frame (floor_<k>)
geometry_msgs/PointStamped arrival       # the first keyframe after it, in floor_<to_floor>
                                         # (departure equals arrival when no keyframe before it is on a floor)
