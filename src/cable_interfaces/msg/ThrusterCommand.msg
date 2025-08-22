# Thruster command for BlueROV2
std_msgs/Header header

# PWM values for 8 thrusters (1100-1900, 1500=stop)
uint16[8] pwm_values

# Thruster names for reference
string[8] thruster_names

# Command timeout (safety feature)
builtin_interfaces/Duration timeout

# Safety override
bool emergency_stop