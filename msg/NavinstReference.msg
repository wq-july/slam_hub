# Flattened official INSPVA / PoseWithEuler. Values and ROS timestamps unchanged.
std_msgs/Header header
bool geodetic
# Urban: longitude [deg], latitude [deg], ellipsoid height [m]. Indoor: XYZ [m].
float64[3] position
# NovAtel RFU convention: roll about Y, pitch about X, azimuth clockwise from N.
float64 roll
float64 pitch
float64 azimuth
bool has_velocity
# East, north, up [m/s]. No velocity is fabricated for indoor pose-only truth.
float64[3] velocity
bool has_status
uint32 status
uint16 gps_week
uint32 gps_milliseconds
