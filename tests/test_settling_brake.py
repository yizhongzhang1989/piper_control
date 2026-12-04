"""Bounded sampled braking, ownership and hold tests; no physical devices."""
import math

import pytest

from piper_control.backends.motor_feedback import EncoderSample
from piper_control.backends.settling_brake import SettlingBrake


def sample(velocity=.2, age=.001):
    return EncoderSample((.1,)*6, (.1,)*6, (velocity,)*6, age)


@pytest.mark.parametrize('velocity', [-.2, .2])
def test_braking_growth_is_bounded_and_always_opposes_the_sample(velocity):
    brake=SettlingBrake(gains=[1.]*6, limits=[.08]*6, rate=1.)
    previous=0.
    for _ in range(40):
        output=brake.evaluate(sample(velocity), [0.]*6, .005, active=True)
        assert all(t*velocity<=0 and abs(t)<=.08 for t in output)
        assert 0<=abs(output[0])-previous<=.0050000001
        previous=abs(output[0])
    assert output==pytest.approx([-math.copysign(.08,velocity)]*6)
    # A sudden slow-down must not retain a large opposing force; a reversal
    # must not turn a previous brake demand into a driving force.
    assert brake.evaluate(sample(velocity/100),[0.]*6,.005,active=True)==[0.]*6
    assert brake.evaluate(sample(-velocity),[0.]*6,.005,active=True)==pytest.approx([math.copysign(.005,velocity)]*6)


def test_velocity_reduction_releases_without_rate_limited_force_lag():
    brake=SettlingBrake(gains=[1.]*6,rate=2.)
    for _ in range(20):brake.evaluate(sample(),[0.]*6,.005,active=True)
    assert brake.evaluate(sample(.003),[0.]*6,.005,active=True)==pytest.approx([-.001]*6)


@pytest.mark.parametrize('dt',[0.,float('nan'),float('inf'),.021,.00001])
def test_scheduler_discontinuity_clears_the_dynamic_effort(dt):
    brake=SettlingBrake(gains=[1.]*6)
    brake.evaluate(sample(),[0.]*6,.005,active=True)
    assert brake.evaluate(sample(),[0.]*6,dt,active=True)==[0.]*6
    assert not brake.last['active']


@pytest.mark.parametrize('invalid_sample',[
    sample(age=.031), sample(age=float('nan')), sample(float('nan')),
    EncoderSample((.1,)*6,(.1,)*6,(.2,)*6,.001,motor_age=(.001,)*5+(.031,)),
])
def test_enabled_braking_rejects_stale_or_invalid_feedback(invalid_sample):
    brake=SettlingBrake(gains=[1.]*6)
    with pytest.raises(RuntimeError):brake.evaluate(invalid_sample,[0.]*6,.005,active=True)


@pytest.mark.parametrize('options',[
    dict(gains=[1.01]*6),dict(gains=[float('nan')]*6),dict(limits=[.101]*6),
    dict(limits=[0.]*6),dict(rate=2.1),dict(rate=float('nan')),
])
def test_configuration_has_fixed_upper_bounds(options):
    with pytest.raises(ValueError):SettlingBrake(**options)


def test_default_disabled_inactive_and_moving_reference_always_clear_output():
    brake=SettlingBrake()
    assert brake.evaluate(sample(),[0.]*6,.005,active=True)==[0.]*6
    brake.gains=(1.,)*6
    brake.evaluate(sample(),[0.]*6,.005,active=True)
    assert brake.evaluate(sample(),[0.]*6,.005,active=False)==[0.]*6
    brake.evaluate(sample(),[0.]*6,.005,active=True)
    assert brake.evaluate(sample(),[0.,0.,.01,0.,0.,0.],.005,active=True)==[0.]*6


def test_hardware_tracking_adds_only_brake_and_stop_preserves_target_and_gains(tmp_path):
    from test_tracking import Raw,Receiver,Feedforward,Q,MOTOR
    from piper_control.backends.tracking import TrackingBackend
    receiver=Receiver();raw=Raw();raw.kp=list(raw.kp);raw.kd=list(raw.kd)
    b=TrackingBackend(raw,{'settling_brake':dict(gains=[0.,0.,0.,0.,1.,0.])},
        receiver=receiver,feedforward=Feedforward(),state_path=tmp_path/'state.json')
    try:
        b._freeze_until=0;kp,kd=raw.kp[:],raw.kd[:];offset=b.mapper.offset;bias=b.integral.bias
        receiver.value=EncoderSample(MOTOR,Q,(0.,0.,0.,0.,.2,0.),.001)
        b.command(Q)
        assert raw.sent[-1][2]==pytest.approx([0.,0.,0.,0.,-.005,0.])
        target=raw.sent[-1][0]
        b.set_tracking_active(False);b.command(Q)
        assert raw.sent[-1]==(target,(0.,)*6,(0.,)*6)
        assert raw.kp==kp and raw.kd==kd and b.mapper.offset==offset and b.integral.bias==bias
        assert b.read()['positions']==list(Q)
        # Hold handoff drops additive effort and keeps the reached actuator,
        # including if called while the last computed brake was nonzero.
        b.set_tracking_active(True);b.command(Q);b.hold()
        assert raw.held==target and raw.sent[-1][2]==(0.,)*6
    finally:b.close()


def test_stale_brake_feedback_cannot_publish_new_actuator_effort(tmp_path):
    from test_tracking import Raw,Receiver,Feedforward,Q,MOTOR
    from piper_control.backends.tracking import TrackingBackend
    receiver=Receiver();raw=Raw()
    b=TrackingBackend(raw,{'settling_brake':dict(gains=[1.]*6)},receiver=receiver,
        feedforward=Feedforward(),state_path=tmp_path/'state.json')
    try:
        b._freeze_until=0;receiver.value=EncoderSample(MOTOR,Q,(.2,)*6,.001);b.command(Q);count=len(raw.sent)
        receiver.value=EncoderSample(MOTOR,Q,(.2,)*6,.04)
        b.integral.gains=(1.,)*6
        retained=b.integral.bias
        with pytest.raises(RuntimeError):b.command([q+.004 for q in Q])
        assert len(raw.sent)==count
        assert b.integral.bias==retained
        b.set_tracking_active(False);b.command(Q)
        assert raw.sent[-1][2]==(0.,)*6
    finally:b.close()


def test_runtime_settings_use_existing_idle_lease_and_revision_guards(tmp_path):
    from robot_application_toolkit.control_lease import control_scope
    from piper_control.model import RobotModel
    from piper_control.backends.simulation import SimulationBackend
    from piper_control.controller import RobotController
    from piper_control.settings import RuntimeSettings
    model=RobotModel();b=SimulationBackend(model);c=RobotController(b,model);c._settings=RuntimeSettings(c,tmp_path)
    try:
        c.enable();before=c.state();settings=c.settings();lease=c.acquire_control('brake-test',3)
        with pytest.raises(RuntimeError):c.configure_settings({'settling_brake.gains':[1.]*6})
        with control_scope(lease['token']):
            changed=c.configure_settings({'settling_brake.gains':[0.,0.,0.,0.,.5,0.]},revision=settings['revision'])
            assert c.state()['target_positions']==before['target_positions']
            assert c.state()['positions']==before['positions']
            assert b.settling_brake.last['torque']==[0.]*6
            with pytest.raises(ValueError):c.configure_settings({'settling_brake.rate':3.})
            assert c.settings()['values']==changed['values']
            with pytest.raises(RuntimeError,match='refresh'):c.configure_settings({'settling_brake.rate':2.},revision=settings['revision'])
            target=list(before['positions']);target[0]+=.001;c.movej(target,duration=1.)
            with pytest.raises(RuntimeError,match='Stop motion'):c.configure_settings({'settling_brake.gains':[0.]*6})
            c.stop();c.configure_settings({'settling_brake.gains':[0.]*6});c.release_control()
    finally:c.close()


def test_native_encoding_preserves_gains_and_bounds_additive_effort():
    from piper_x_driver import _core
    from test_hold_gain_preflight import basis,CONFIG
    from piper_control.backends.hold_gain_preflight import equivalent_effort
    feedback,command,settings,_,q=basis();shadow=_core.MitShadow(str(CONFIG),'arm_1',settings)
    for _ in range(600):shadow.step(feedback,command,.005)
    original=shadow.step(feedback,command,.005)
    original_effort=equivalent_effort(original['frames'],q,[0.]*6)
    for effort in [-.08,-.01,-.005,0.,.005,.01,.08]:
        command['torque']=[0.]*4+[effort,0.]
        row=shadow.step(feedback,command,.005)
        assert row['computed_output']['kp']==original['computed_output']['kp']
        assert row['computed_output']['kd']==original['computed_output']['kd']
        result=equivalent_effort(row['frames'],q,[0.]*6)
        for j in range(6):
            delta=result[j]-original_effort[j]
            assert abs(delta-(effort if j==4 else 0.))<=32/4095+1e-10
        assert not row['hardware_io']
    command['torque']=[0.]*6
    assert shadow.step(feedback,command,.005)['frames']==original['frames']
