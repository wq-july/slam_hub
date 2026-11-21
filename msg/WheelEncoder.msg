# 累计 uint16 轮脉冲计数，回绕为 65535 -> 0；无脉冲源时置为 false。
std_msgs/Header header
bool has_wheel_speed
float64 velocity_rl
float64 velocity_rr
bool has_wheel_pulses
uint16 pulse_rl
uint16 pulse_rr
