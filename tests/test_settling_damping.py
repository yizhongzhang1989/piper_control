"""Native gain schedule and transaction tests; no physical improvement claim."""
import copy
import pytest

from piper_control.backends.motor_feedback import EncoderSample
from piper_control.backends.tracking import TrackingBackend
from test_tracking import Raw, Receiver, Feedforward, Q, MOTOR


def make_backend(tmp_path, **settings):
    raw=Raw();raw.kd=list(raw.kd)
    b=TrackingBackend(raw,settings,receiver=Receiver(),feedforward=Feedforward(),
                      state_path=tmp_path/'state.json')
    b._freeze_until=0
    return b


def test_zero_default_preserves_reference_schedule_even_with_measured_motion(tmp_path):
    b=make_backend(tmp_path)
    try:
        original=list(b.raw.kd)
        b.receiver.value=EncoderSample(MOTOR,Q,(0.,0.,0.,0.,.1,0.),.001)
        for _ in range(50):b.command(Q)
        assert b.raw.kd==original and b.raw.sent[-1][0]==MOTOR
        assert b.read()['extra']['tracking_damping']['settling_increment']==(0.,)*6
    finally:b.close()


def test_stationary_reference_axis_gets_bounded_damping_only_while_active(tmp_path):
    b=make_backend(tmp_path,settling_kd_increment=[0.,0.,0.,0.,.5,0.])
    try:
        original=list(b.raw.kd);b.set_tracking_active(False)
        b.command(Q);assert b.raw.kd==original
        b.set_tracking_active(True)
        previous=b.raw.kd[4]
        for _ in range(60):
            b.command(Q,[.01,0,0,0,0,0])
            assert 0<=b.raw.kd[4]-previous<=.0100000001
            previous=b.raw.kd[4]
        assert b.raw.kd[4]==pytest.approx(original[4]+.5)
        # No torque pulse, position rebasing, bias reset or public feedback change.
        assert b.raw.sent[-1][0]==MOTOR and b.raw.sent[-1][2]==(0.,)*6
        assert b.read()['positions']==list(Q)
        b.set_tracking_active(False)
        for _ in range(60):b.command(Q)
        assert b.raw.kd==pytest.approx(original)
    finally:b.close()


def test_freshness_rejection_cannot_ramp_or_publish_new_gains(tmp_path):
    b=make_backend(tmp_path,settling_kd_increment=[0.,0.,0.,0.,.5,0.])
    try:
        original=list(b.raw.kd);count=len(b.raw.sent)
        b.receiver.value=EncoderSample(MOTOR,Q,(0.,)*6,1.)
        with pytest.raises(RuntimeError):b.command(Q)
        assert b.raw.kd==original and len(b.raw.sent)==count
    finally:b.close()


def test_shutdown_ramps_to_original_hold_with_same_actuator_target(tmp_path):
    b=make_backend(tmp_path,settling_kd_increment=[0.,0.,0.,0.,.5,0.])
    try:
        original=list(b.raw.kd)
        for _ in range(60):b.command(Q)
        target=b.raw.sent[-1][0];count=len(b.raw.sent)
        b.hold()
        assert b.raw.kd==pytest.approx(original) and b.raw.held==target
        assert all(q==target and dq==(0.,)*6 and torque==(0.,)*6 for q,dq,torque in b.raw.sent[count:])
    finally:b.close()


@pytest.mark.parametrize('settings',[
    dict(settling_kd_increment=[-.1]*6),dict(settling_kd_increment=[1.1]*6),
    dict(settling_kd_increment=[float('nan')]*6),dict(settling_kd_increment=[.2]*5),
    dict(settling_kd_increment=[1.]*6,gain_ramp_rate=.1),
])
def test_invalid_or_unreachable_schedule_rejected(tmp_path,settings):
    with pytest.raises(ValueError):make_backend(tmp_path,**settings)


def test_enabled_idle_configuration_preserves_hold_and_rejects_motion_or_static_bypass(tmp_path):
    from robot_application_toolkit.control_lease import control_scope
    from piper_control.model import RobotModel
    from piper_control.backends.simulation import SimulationBackend
    from piper_control.controller import RobotController
    from piper_control.settings import RuntimeSettings
    model=RobotModel();b=SimulationBackend(model);c=RobotController(b,model)
    c._settings=RuntimeSettings(c,tmp_path)
    try:
        c.enable();before=c.state();settings=c.settings();kd=b.kd.copy()
        lease=c.acquire_control('settling-damping-test',3)
        with pytest.raises(RuntimeError):c.configure_settings({'motor.settling_kd_increment':[.5]*6})
        with control_scope(lease['token']):
            changed=c.configure_settings({'motor.settling_kd_increment':[0.,0.,0.,0.,.5,0.]},revision=settings['revision'])
            assert c.state()['target_positions']==before['target_positions']
            assert c.state()['positions']==before['positions'] and list(b.kd)==list(kd)
            static=list(settings['values']['motor.kd']);static[4]+=.1
            with pytest.raises(RuntimeError,match='Disable motors'):
                c.configure_settings({'motor.kd':static})
            for value in [[1.1]*6,[-.1]*6]:
                with pytest.raises(ValueError):c.configure_settings({'motor.settling_kd_increment':value})
            with pytest.raises(RuntimeError,match='refresh'):
                c.configure_settings({'motor.settling_kd_increment':[0.]*6},revision=settings['revision'])
            assert c.settings()['values']==changed['values']
            target=copy.copy(before['positions']);target[0]+=.001;c.movej(target,duration=1.)
            with pytest.raises(RuntimeError,match='Stop motion'):
                c.configure_settings({'motor.settling_kd_increment':[0.]*6})
            c.stop();c.configure_settings({'motor.settling_kd_increment':[0.]*6});c.release_control()
    finally:c.close()


def test_simulation_schedule_has_same_active_and_idle_gain_semantics():
    from piper_control.backends.simulation import SimulationBackend
    b=SimulationBackend(settling_kd_increment=[0.,0.,0.,0.,.3,0.])
    try:
        b.enable(True);b.set_tracking_active(False);original=b.kd.copy()
        b.step(.005);assert b.kd==pytest.approx(original)
        b.set_tracking_active(True)
        for _ in range(40):b.step(.005)
        assert b.kd[4]==pytest.approx(original[4]+.3)
        b.set_tracking_active(False)
        for _ in range(40):b.step(.005)
        assert b.kd==pytest.approx(original)
    finally:b.close()


def test_native_damping_changes_only_gain_field_with_bounded_protocol_effect():
    from piper_x_driver import _core
    from piper_control.backends.hold_gain_preflight import decode_hold_frames, equivalent_effort
    from test_hold_gain_preflight import basis, CONFIG
    feedback,command,settings,_,q=basis()
    shadow=_core.MitShadow(str(CONFIG),'arm_1',settings)
    for _ in range(600):shadow.step(feedback,command,.005)
    baseline=shadow.step(feedback,command,.005)
    before=decode_hold_frames(baseline['frames'])
    command['kd'][4]+=.3
    changed=shadow.step(feedback,command,.005)
    after=decode_hold_frames(changed['frames'])
    for j in range(6):
        for key in ['position','velocity','kp','torque']:
            assert before[j][key]==after[j][key]
        if j!=4:assert before[j]['kd']==after[j]['kd']
    assert 0<after[4]['kd']-before[4]['kd']<.55
    for velocity in [-.15,0.,.15]:
        v=[0.]*4+[velocity,0.]
        a=equivalent_effort(baseline['frames'],q,v)
        b=equivalent_effort(changed['frames'],q,v)
        assert abs(b[4]-a[4])<.09  # Protocol equivalent, not measured physical torque.
    command['kd'][4]-=.3
    assert shadow.step(feedback,command,.005)['frames']==baseline['frames']
    assert not changed['hardware_io']
