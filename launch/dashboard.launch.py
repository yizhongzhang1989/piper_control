"""Attach a dashboard to an existing controller without opening hardware."""

from piper_control.launching import description


def generate_launch_description():
    return description(dashboard_only=True)
