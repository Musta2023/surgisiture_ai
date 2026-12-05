# Per-joint servo calibration and kinematic constraint parameters.

string joint_name
uint8 pca9685_channel

uint16 pwm_min_us
uint16 pwm_max_us
uint16 pwm_neutral_us

float64 rad_min
float64 rad_max
float64 rad_offset
bool inverted

float64 max_velocity_rad_s
float64 max_acceleration_rad_s2
