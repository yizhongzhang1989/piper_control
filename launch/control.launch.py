"""ros2_control manager, Piper hardware and an optional independent dashboard."""

from piper_control.ros2_launch import description


def generate_launch_description():
    return description()
