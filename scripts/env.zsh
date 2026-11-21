# Source from zsh.
_msf_root=${${(%):-%N}:A:h:h}
source /opt/ros/jazzy/setup.zsh
source "$_msf_root/build/install/setup.zsh"
# Local DDS transport verified on this WSL host.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$_msf_root/config/fastdds-wsl.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
unset ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
unset _msf_root
