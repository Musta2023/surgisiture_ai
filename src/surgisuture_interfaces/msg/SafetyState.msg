# System-wide safety supervisor state.
# Software safety NEVER replaces the independent hardware servo-power E-stop.

std_msgs/Header header

uint8 MODE_DISARMED=0
uint8 MODE_SIMULATION=1
uint8 MODE_TELEOP_SUPERVISED=2
uint8 MODE_AUTONOMOUS_SUPERVISED=3
uint8 MODE_FAULT=4
uint8 MODE_ESTOP=5

uint8 mode
bool software_estop_active
bool hardware_estop_active
bool motion_permitted
bool calibration_valid

string[] active_faults
