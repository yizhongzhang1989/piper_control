"""Real DDS adapter with injected firmware telemetry; no CAN or physical motion."""
import os

import pytest

from test_firmware_joint_ros import ros_driver, wait_for

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_ROS') != '1',
                                reason='Opt-in isolated DDS test')


def test_physical_cycle_recovers_fresh_target_and_stamps_every_transport(ros_driver):
    e = ros_driver
    with e.lock:
        e.fake.fw.update(ctrl_mode=2, teach_status=1)
        e.fake.native.update(mode='physical_teach', mit_ready=False, mit_target=None,
                             physical_teach=dict(active=True, pending=True, generation=1))
    wait_for(lambda: e.raw.read()['physical_teach'].get('generation') == 1)
    before = len(e.fake.sent)
    with pytest.raises(RuntimeError, match='Physical'):
        e.raw.command([0.]*6)
    with pytest.raises(RuntimeError, match='physical'):
        e.raw.resume_physical_teach()
    e.raw.hold()
    assert len(e.fake.sent) == before and not e.fake.modes
    with e.lock:
        e.fake.q[0] += .2
        e.fake.fw['teach_status'] = 2
        e.fake.native['physical_teach']['active'] = False
        e.fake.native['mode'] = 'physical_teach_released'
    wait_for(lambda: not e.raw.read()['physical_teach']['active'])
    assert e.raw.resume_physical_teach() == e.fake.motor()
    assert e.raw.initial_target == e.fake.motor()
    e.raw.command_freedrive(e.raw.initial_target)
    wait_for(lambda: bool(e.gain_messages))
    assert e.gain_messages[-1][0] == [0.]*6
    e.raw.firmware_request_mode('joint_stream')
    e.raw.firmware_send_joints(e.fake.q, 2)
    wait_for(lambda: len(e.generations) >= 4)
    assert e.generations[:2] == [('mode', 1), ('mit', 1)]
    assert sorted(e.generations[2:]) == [('joints', 1), ('mode', 1)]
