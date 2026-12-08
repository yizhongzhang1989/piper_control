# All six targets are mandatory. No implicit gripper or mode changes.
float64[6] position
uint8 speed_percent

# Physical-button generation from control_state; pre-button commands are rejected.
uint64 physical_teach_generation
