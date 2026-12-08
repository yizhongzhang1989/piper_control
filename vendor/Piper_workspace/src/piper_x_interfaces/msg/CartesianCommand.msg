# Base-to-flange [x,y,z,roll,pitch,yaw], in m and rad.
float64[6] pose
uint8 speed_percent

# Physical-button generation from control_state; pre-button commands are rejected.
uint64 physical_teach_generation
