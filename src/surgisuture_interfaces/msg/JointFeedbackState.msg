# Explicitly separates master sensor feedback, follower open-loop commands,
# open-loop estimates, and verified physical follower feedback.
# MG996R servos provide NO physical position feedback; has_follower_physical_feedback
# MUST remain false unless physical encoders are installed on the follower arm.

std_msgs/Header header

string[] joint_names

# Measured positions from ESP32 Master potentiometers (rad)
float64[] master_measured_positions

# Target positions commanded to ESP32 Slave (rad)
float64[] follower_commanded_positions

# Open-loop rate/acceleration-limited estimated positions on Slave (rad)
float64[] follower_estimated_positions

# Physically measured follower joint positions (rad) - empty unless encoders exist
float64[] follower_measured_positions

bool has_master_feedback
bool has_follower_physical_feedback
