"""Exercise vendor service semantics without a node, a CAN socket or a robot."""
import copy
import threading
import time
from types import SimpleNamespace

import pytest

from piper_control.backends.hardware import HardwareBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.settings import RuntimeSettings


@pytest.fixture
def disabled_driver(tmp_path):
    # Only ROS message encoding is used. No rclpy context/node is initialized.
    pytest.importorskip('rclpy.parameter')
    b=HardwareBackend.__new__(HardwareBackend)
    b.namespace='/offline_tuning'
    b.kp=[17.,16.,15.,4.,3.,3.];b.kd=[5.99,6.06,3.16,.53,.3,.08]
    b.config=dict(end_effector='gripper_with_wrench',gravity_scale=.89,friction_scale=0.,
        s_a=2.,adaptive_stiffness_b=.08,adaptive_stiffness_power=3.,offset_ramp_s=2.,
        friction_error_epsilon=.05,friction_velocity_epsilon=.02,target_velocity_cutoff_hz=5.)
    b.config_path=tmp_path/'arm.yaml';b.config_path.write_text('original source bytes\n')
    b.gravity_scale=.89;b.friction_scale=0.
    b._lock=threading.RLock()
    b._status=SimpleNamespace(motor_enabled=[False]*6,motor_enable_valid=[True]*6)
    b._control_received=time.monotonic()
    b._control=dict(configuration=copy.deepcopy(b.config),mode='standby',
        gravity_scale_applied=.89,friction_scale_applied=0.,s_a_applied=.25,
        wrench_estimation_enabled=False)
    b._runtime_driver_parameters={k:b.config[k] for k in ('s_a','adaptive_stiffness_b','adaptive_stiffness_power',
        'offset_ramp_s','friction_error_epsilon','friction_velocity_epsilon','target_velocity_cutoff_hz')}
    b._runtime_driver_parameters.update(s_a=3.,wrench_estimation_enabled=False)
    configured=dict(gravity_scale=.89,friction_scale=0.,**b._runtime_driver_parameters)
    ros_parameters=dict(b._runtime_driver_parameters)
    b._last_target=None;b.initial_target=[0.,.5,-.5,0.,.2,0.]
    b._ConfigureArm=b._SetParametersAtomically=b._GetParameters=SimpleNamespace(Request=SimpleNamespace)
    b._configure_client=object();b._parameters_client=object();b._get_parameters_client=object()
    b.read=lambda:dict(connected=True,enabled=any(b._status.motor_enabled),feedback_age=0.,
        positions=list(b.initial_target),velocities=[0.]*6,efforts=[0.]*6,errors=[],extra=dict(driver=copy.deepcopy(b._control)))
    calls=[]
    def command(*args,**kwargs):raise AssertionError('Disabled tuning must not send motion/keepalive commands')
    b.command=command
    def call(client,request,timeout=5.,keepalive=None):
        assert keepalive is None
        calls.append(client)
        if client is b._configure_client:
            if request.friction_scale < -1:
                configured['friction_scale']=-request.friction_scale-4
                configured['s_a']=b.config['s_a']  # Native restore branch resets s_a.
            else:
                configured.update(gravity_scale=request.gravity_scale,friction_scale=request.friction_scale)
                configured.update({k:b.config[k] for k in ros_parameters if k in b.config})
                b.config_path.write_text('vendor service rewrote the source\n')
            # Deliberately retain old *_applied values. They only ramp in send_mit.
            return SimpleNamespace(success=True)
        if client is b._parameters_client:
            for param in request.parameters:
                value=param.value.bool_value if param.value.type==1 else param.value.double_value
                configured[param.name]=value;ros_parameters[param.name]=value
            return SimpleNamespace(result=SimpleNamespace(successful=True))
        if client is b._get_parameters_client:
            return SimpleNamespace(values=[SimpleNamespace(bool_value=bool(ros_parameters[k]),double_value=float(ros_parameters[k])) for k in request.names])
        raise AssertionError('Unexpected service')
    b._call=call
    c=RobotController(b,RobotModel())
    c._settings=RuntimeSettings(c,tmp_path/'profiles')
    return SimpleNamespace(backend=b,controller=c,configured=configured,calls=calls)


def test_disabled_compensation_acknowledgement_does_not_wait_for_mit_output(disabled_driver):
    d=disabled_driver;b=d.backend;c=d.controller
    result=c.configure_settings({'driver.gravity_scale':.5,'driver.friction_scale':.6})
    assert result['values']['driver.gravity_scale']==.5
    assert result['values']['driver.friction_scale']==.6
    assert result['applied']['driver.gravity_scale']==.89
    assert result['applied']['driver.friction_scale']==0.
    assert d.configured['s_a']==3.  # Retain requested, not partly applied, stiffness.
    assert b.config_path.read_text()=='original source bytes\n'
    # Returning to a value equal to old feedback still requires a new request.
    c.configure_settings({'driver.gravity_scale':.89,'driver.friction_scale':0.})
    assert d.configured['gravity_scale']==.89 and d.configured['friction_scale']==0.
    assert d.calls.count(b._configure_client)==2


def test_friction_only_change_preserves_other_runtime_settings(disabled_driver):
    d=disabled_driver
    d.controller.configure_settings({'driver.friction_scale':.6})
    assert d.configured['s_a']==3.
    assert d.configured['gravity_scale']==.89
    assert d.controller.settings()['values']['driver.friction_scale']==.6
    d.controller.save_settings('pending')
    saved=d.controller.load_settings('pending')
    assert saved['values']['driver.friction_scale']==.6
    assert saved['values']['driver.s_a']==3.


def test_native_invalid_filter_and_unknown_motor_enable_rejected_before_services(disabled_driver):
    d=disabled_driver
    with pytest.raises(ValueError):
        d.controller.configure_settings({'driver.gravity_scale':.5,'driver.target_velocity_cutoff_hz':0.})
    d.backend._status.motor_enable_valid[2]=False
    with pytest.raises(RuntimeError,match='confirmed disabled'):
        d.controller.configure_settings({'motor.kp':[20.]*6})
    assert d.calls==[]


def test_calibration_reload_preserves_pending_parameters(disabled_driver):
    d=disabled_driver;b=d.backend
    b.gravity_scale=.5;b.friction_scale=.6
    b.reload_calibration()
    assert d.configured['gravity_scale']==.5 and d.configured['friction_scale']==.6
    assert d.configured['s_a']==3.
    assert b.config_path.read_text()=='original source bytes\n'
