"""Publish unified feedback from an existing driver without a command transport.

This process never starts RobotController's control loop or HardwareBackend's
ownership, guardian, command publishers or services. Native driver startup must
be handled separately; use startup_mode=observe for passive CAN acquisition.
"""

import argparse
import json
from pathlib import Path
import threading
import time

import yaml

from robot_runtime_common.serialization import json_scalar

from .backends.hardware import HardwareBackend


class FeedbackReader:
    """Reuse the controller's telemetry interpretation, exposing only read()."""

    name = 'hardware'
    _on_joints = HardwareBackend._on_joints
    _on_status = HardwareBackend._on_status
    _on_control = HardwareBackend._on_control

    def __init__(self, config):
        self.config = config
        self.namespace = config['namespace'].rstrip('/')
        self.kp, self.kd = list(config['kp']), list(config['kd'])
        self.friction_scale = None
        self.driver_process = None
        self._lock = threading.RLock()
        self._positions = None
        self._velocities, self._efforts = [], []
        self._joint_received = self._status_received = self._control_received = 0.
        self._ready_since = None
        self._status = None
        self._control = {}

    def read(self):
        state = HardwareBackend.read(self)
        state['command_ready'] = False
        state['extra']['observation_only'] = True
        # Configuration is not proof of gains currently applied by the firmware.
        state['extra'].pop('command_gains', None)
        if self._status is not None and self._status.teach_status == 1:
            state['errors'].append('firmware reports teaching mode (teach_status=1); observation only')
        return state


def attach_feedback(node, reader):
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from piper_x_interfaces.msg import ArmStatus

    for suffix, message, callback in (
        ('joint_states_feedback', JointState, reader._on_joints),
        ('arm_status', ArmStatus, reader._on_status),
        ('control_state', String, reader._on_control),
    ):
        node.create_subscription(message, reader.namespace + '/' + suffix, callback, 1)


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from robot_runtime_common.parameters import ParameterSpec
    from robot_status_redis.parameters import configure
    from robot_status_redis.mirror import create_mirror
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    from .controller import RobotController
    from .model import RobotModel

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', required=True)
    parser.add_argument('--arm', default='arm_2')
    parser.add_argument('--namespace', default='/robot')
    parser.add_argument('--information-output', required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    config = yaml.safe_load((Path(args.workspace) / 'config' / 'arms' / (args.arm + '.yaml')).read_text())
    reader = FeedbackReader(config)
    controller = RobotController(reader, RobotModel(end_effector=config['end_effector']))
    information = controller.info()
    information.update(capabilities=[], observation_only=True, control_rate_hz=0.)
    rclpy.init()
    node = rclpy.create_node('piper_feedback_observer', namespace=args.namespace)
    parameters = configure(node, {
        'robot_namespace': ParameterSpec(args.namespace, choices=(args.namespace,)),
        'arm': ParameterSpec(args.arm, choices=(args.arm,)),
        'workspace': ParameterSpec(args.workspace, choices=(args.workspace,)),
        'publish_hz': ParameterSpec(50.0, minimum=1.0, maximum=200.0),
        'information_output': ParameterSpec(args.information_output),
    })
    mirror = create_mirror(node, parameters)
    try:
        deadline = time.monotonic() + 1.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.count_publishers(args.namespace.rstrip('/') + '/state'):
                raise RuntimeError('state already has a publisher; observation refused')
        attach_feedback(node, reader)
        state_pub = node.create_publisher(String, 'state', 1)
        joints_pub = node.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        pose_pub = node.create_publisher(PoseStamped, 'tcp_pose', qos_profile_sensor_data)
        Path(parameters["information_output"]).write_text(json.dumps(information, indent=2))

        def publish():
            if len(reader.read()['positions']) != 6:
                return
            state = controller.state()
            state['mode'] = 'fault' if state['errors'] else 'observe'
            if mirror:
                mirror.publish(state)
            state_pub.publish(String(data=json.dumps(state, allow_nan=False, default=json_scalar)))
            if not state['connected']:
                return
            joints = JointState()
            joints.header.stamp = node.get_clock().now().to_msg()
            joints.name = state['joint_names']
            joints.position, joints.velocity, joints.effort = (
                state['positions'], state['velocities'], state['efforts'])
            joints_pub.publish(joints)
            pose = PoseStamped()
            pose.header = joints.header
            pose.header.frame_id = 'base_link'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = state['tcp_pose']['position']
            (pose.pose.orientation.x, pose.pose.orientation.y,
             pose.pose.orientation.z, pose.pose.orientation.w) = state['tcp_pose']['orientation']
            pose_pub.publish(pose)

        node.create_timer(1 / parameters["publish_hz"], publish)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # No controller.close(): that path belongs to an active command owner.
        if mirror:
            mirror.close()
        parameters.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
