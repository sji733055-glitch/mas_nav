# Velocity and chassis mode belong to the same control tick.
std_msgs/Header header
# Translation in header.frame_id, m/s.
float32 vx
float32 vy
# Angular velocity around +Z, rad/s, counterclockwise positive.
float32 w
uint8 mode
