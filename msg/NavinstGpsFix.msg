# Selected GPSFix fields, copied without unit or confidence conversion.
std_msgs/Header header
int16 status
uint16 satellites_used
uint16 motion_source
uint16 position_source
float64 latitude
float64 longitude
float64 altitude
float64 track
float64 speed
float64 climb
# These err_* fields are receiver 95% confidence uncertainties, not 1-sigma.
float64 err_horz
float64 err_vert
float64 err_speed
float64[9] position_covariance
uint8 position_covariance_type
