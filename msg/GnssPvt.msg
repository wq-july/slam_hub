# M3DGR UBX-NAV-PVT: same fields and units as gnss_comm/GnssPVTSolnMsg.
# The nested GNSS time is flattened; no precision/covariance is synthesized.
uint32 time_week
float64 time_tow
uint8 fix_type
bool valid_fix
bool diff_soln
uint8 carr_soln
uint8 num_sv
float64 latitude
float64 longitude
float64 altitude
float64 height_msl
float64 h_acc
float64 v_acc
float64 p_dop
float64 vel_n
float64 vel_e
float64 vel_d
float64 vel_acc
