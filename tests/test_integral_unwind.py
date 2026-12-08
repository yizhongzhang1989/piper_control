"""Optional bias release tests; no ROS, CAN or real robot construction."""
import pytest
from piper_control.backends.position_integral import PositionIntegral


def integral(**kwargs):
    return PositionIntegral(gains=[1.]*6, bias=[.015]*6, deadband=.0002,
                            unwind_gains=[1.]*6, unwind_rate=.05, **kwargs)


@pytest.mark.parametrize('sign',[-1.,1.])
def test_overshoot_releases_bias_with_a_bounded_velocity_term(sign):
    value=PositionIntegral(gains=[1.]*6,bias=[sign*.015]*6,deadband=.0002,
                           unwind_gains=[1.]*6,unwind_rate=.05)
    value.advance([0.]*6,[sign*.004]*6,.005,[0.]*6,motor_velocity=[sign*.2]*6)
    assert value.bias==pytest.approx([sign*.01475]*6)
    assert value.unwinding==(True,)*6
    # An observation outage cannot be repaid as a large release.
    before=value.bias
    value.advance([0.]*6,[sign*.004]*6,10.,[0.]*6,motor_velocity=[sign*.2]*6)
    assert max(abs(a-b) for a,b in zip(before,value.bias))<=.00100000001


@pytest.mark.parametrize('measured,reference,motor_velocity',[
    (-.004,0.,.2),  # Still short of the target: retained bias may support a load.
    (.004,0.,0.),  # Static load, no breakaway observation.
    (.004,0.,-.2),  # Returning toward the goal.
    (.004,.2,.2),  # Reference already requests the observed motion.
    (.004,.3,.2),  # The motor is slower than the reference.
    (.0001,0.,.2),  # Within the existing error deadband.
])
def test_no_release_when_velocity_or_error_does_not_support_it(measured,reference,motor_velocity):
    value=integral();baseline=PositionIntegral(gains=[1.]*6,bias=[.015]*6,deadband=.0002)
    for controller in [value,baseline]:
        controller.advance([0.]*6,[measured]*6,.005,[reference]*6,motor_velocity=[motor_velocity]*6)
    assert value.bias==baseline.bias
    assert value.unwinding==(False,)*6


def test_additional_release_cannot_create_opposite_bias():
    value=PositionIntegral(gains=[.1]*6,bias=[.00001]*6,deadband=.0002,
                           unwind_gains=[1.]*6,unwind_rate=.05)
    value.advance([0.]*6,[.001]*6,.005,[0.]*6,motor_velocity=[.2]*6)
    assert value.bias==(0.,)*6
    assert value.unwinding==(True,)*6


def test_frozen_axis_and_reference_velocity_gate_remain_frozen():
    value=integral(max_velocity=.02);value.gains=(0.,)*6
    value.advance([0.]*6,[.004]*6,.005,[0.]*6)  # Frozen axes need no motor velocity.
    assert value.bias==(.015,)*6
    value.gains=(1.,)*6
    value.advance([0.]*6,[.004]*6,.005,[.03]*6,motor_velocity=[.2]*6)
    assert value.bias==(.015,)*6 and value.velocity_gated
    assert value.unwinding==(False,)*6


@pytest.mark.parametrize('reference,motor',[(None,[.2]*6),([0.]*6,None),([0.]*6,[float('nan')]*6),([0.]*6,[.2]*5)])
def test_enabled_release_requires_valid_velocity_before_mutating_bias(reference,motor):
    value=integral();before=value.bias
    with pytest.raises(ValueError):
        value.advance([0.]*6,[.004]*6,.005,reference,motor_velocity=motor)
    assert value.bias==before


@pytest.mark.parametrize('options',[{'unwind_gains':[1.1]*6},{'unwind_gains':[float('nan')]*6},
                                    {'unwind_rate':0.},{'unwind_rate':.11}])
def test_release_configuration_is_bounded(options):
    with pytest.raises(ValueError):PositionIntegral(**options)


def test_disabled_feature_preserves_old_arithmetic():
    a=PositionIntegral(gains=[1.]*6,bias=[.015]*6);b=PositionIntegral(gains=[1.]*6,bias=[.015]*6,unwind_gains=[0.]*6)
    for q in [.004,-.003,.0001]:
        a.advance([0.]*6,[q]*6,.005)
        b.advance([0.]*6,[q]*6,.005,[0.]*6,motor_velocity=[.2]*6)
        assert a.bias==b.bias


def test_tracking_passes_measured_velocity_and_idle_never_releases_bias(tmp_path):
    from test_tracking import Raw,Receiver,Feedforward,Q,MOTOR
    from piper_control.backends.tracking import TrackingBackend
    from piper_control.backends.motor_feedback import EncoderSample
    b=TrackingBackend(Raw(),{},receiver=Receiver(),feedforward=Feedforward(),state_path=tmp_path/'hold.json')
    try:
        b._freeze_until=0;b.integral.gains=(1.,)*6;b.integral.bias=(.015,)*6;b.integral.unwind_gains=(1.,)*6
        b.set_tracking_active(False);b.command(Q);held=b.raw.sent[-1][0]
        b.receiver.value=EncoderSample(MOTOR,Q,(.2,)*6,.001)
        b.step(.005);b.command(Q)
        assert b.raw.sent[-1][0]==held and b.integral.bias==(.015,)*6
        b.set_tracking_active(True);b.command([q-.004 for q in Q])
        assert b.integral.bias==pytest.approx([.01475]*6)
        state=b.read();assert state['positions']==list(Q)
        assert state['extra']['position_integral']['unwinding']==(True,)*6
        b.set_tracking_active(False)
        assert b.read()['extra']['position_integral']['unwinding']==(False,)*6
    finally:b.close()


def test_runtime_option_is_idle_only_atomic_and_does_not_change_hold(tmp_path):
    from piper_control.model import RobotModel
    from piper_control.backends.simulation import SimulationBackend
    from piper_control.controller import RobotController
    from piper_control.settings import RuntimeSettings
    model=RobotModel();b=SimulationBackend(model);c=RobotController(b,model)
    c._settings=RuntimeSettings(c,tmp_path)
    try:
        c.enable();b._integral.bias=(.015,)*6
        before=c.state();settings=c.settings()
        assert settings['values']['integral.unwind_gains']==[0.]*6
        assert settings['values']['integral.unwind_lead_time']==0.
        assert settings['values']['integral.settling_unwind'] is False
        changed=c.configure_settings({'integral.unwind_gains':[0.,0.,0.,0.,1.,1.],
                                      'integral.unwind_rate':.05,
                                      'integral.unwind_lead_time':.05,
                                      'integral.settling_unwind':True},revision=0)
        assert changed['revision']==1 and b._integral.bias==(.015,)*6
        assert b._integral.settling_unwind is True
        assert c.state()['target_positions']==before['target_positions']
        assert c.state()['positions']==before['positions']
        with pytest.raises(ValueError):
            c.configure_settings({'integral.unwind_gains':[1.]*6,'integral.unwind_rate':.2})
        assert c.settings()['values']==changed['values']
        with pytest.raises(ValueError):
            c.configure_settings({'integral.settling_unwind':1})
        assert c.settings()['values']==changed['values']
        with pytest.raises(RuntimeError,match='refresh'):
            c.configure_settings({'integral.unwind_gains':[0.]*6},revision=0)
        q=list(before['positions']);q[0]+=.001;c.movej(q,duration=1.)
        with pytest.raises(RuntimeError,match='Stop motion'):
            c.configure_settings({'integral.unwind_gains':[0.]*6})
    finally:c.close()


@pytest.mark.parametrize('sign',[-1.,1.])
def test_optional_lookahead_releases_before_crossing_without_rewriting_measurement(sign):
    options=dict(gains=[1.]*6,bias=[sign*.015]*6,deadband=.0002,unwind_gains=[1.]*6)
    ordinary=PositionIntegral(**options);predicted=PositionIntegral(**options,unwind_lead_time=.05)
    measured=[-sign*.002]*6
    for controller in [ordinary,predicted]:
        controller.advance([0.]*6,measured,.005,[0.]*6,motor_velocity=[sign*.1]*6)
    assert measured==[-sign*.002]*6
    assert ordinary.unwinding==(False,)*6 and sign*ordinary.bias[0]>.015
    assert predicted.unwinding==(True,)*6
    assert predicted.bias==pytest.approx([sign*.01475]*6)


@pytest.mark.parametrize('measured,reference,motor_velocity',[
    (-.01,0.,.1),  # Remaining error exceeds travel over the prediction horizon.
    (-.002,.1,.1),  # No excess velocity relative to the reference.
    (-.002,0.,-.1),  # Motion is against the retained bias.
    (-.002,0.,0.),  # No observed motion to extrapolate.
])
def test_lookahead_requires_near_target_excess_motion(measured,reference,motor_velocity):
    value=integral(unwind_lead_time=.05);baseline=integral()
    for controller in [value,baseline]:
        controller.advance([0.]*6,[measured]*6,.005,[reference]*6,motor_velocity=[motor_velocity]*6)
    assert value.bias==baseline.bias and value.unwinding==(False,)*6


def test_lookahead_can_release_inside_deadband_but_cannot_create_bias():
    value=integral(unwind_lead_time=.05);value.bias=(.00001,)*6
    value.advance([0.]*6,[0.]*6,.005,[0.]*6,motor_velocity=[.1]*6)
    assert value.bias==(0.,)*6 and value.unwinding==(True,)*6
    value.advance([0.]*6,[0.]*6,.005,[0.]*6,motor_velocity=[.1]*6)
    assert value.bias==(0.,)*6 and value.unwinding==(False,)*6


@pytest.mark.parametrize('lead',[-.001,.101,float('nan'),float('inf')])
def test_prediction_horizon_rejects_out_of_range_values(lead):
    with pytest.raises(ValueError):PositionIntegral(unwind_lead_time=lead)
