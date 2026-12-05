"""Recovery must precede every possible first publication or configuration write."""
import json

import pytest
from piper_x_driver import _core

from piper_control.backends.retained_gain_observation import damping_candidates
from test_hardware_initialization import startup
from test_declared_holding_damping import witness,IDENTITY
from test_holding_damping import KP,KD,WANTED


@pytest.fixture(params=[2,9])
def recovery(startup,witness,tmp_path,monkeypatch,request):
    e=startup;candidates=damping_candidates(KP,KD,WANTED);held=candidates[83]['kd']
    config=dict(adaptive_stiffness_b=.08,adaptive_stiffness_power=3.)
    factors=[_core.adaptive_stiffness_scale(t-q,2.,.08,3.) for t,q in zip(e.nominal,e.actual)]
    e.Backend.native_gains=dict(mit_target_velocity=[0.]*6,mit_target_torque=[0.]*6,
        applied_kp=[k*m for k,m in zip(KP,factors)],applied_kd=[k*m**.5 for k,m in zip(held,factors)],
        configuration=config,s_a_applied=2.,gravity_scale_applied=.89,friction_scale_applied=0.,
        can_tx_frames=100,can_tx_confirmation=dict(supported=True,failed=False))
    original_tick=e.Backend.tick
    def tick(self):
        self.native_gains['can_tx_frames']=100+int((e.clock.now-1000)*10000)
        original_tick(self)
    monkeypatch.setattr(e.Backend,'tick',tick)
    monkeypatch.setenv('XDG_STATE_HOME',str(tmp_path/'state'))
    folder=tmp_path/'state/piper_control';folder.mkdir(parents=True)
    path=folder/'tracking_fake_initialization_holding_damping.json'
    anchor=dict(nominal=e.nominal,actuator=e.nominal,offset=[0.]*6,bias=[0.]*6,kp=KP,
                driver_configuration=config,scales=[.89,0.,2.],frames={})
    record=dict(schema_version=request.param,id='a'*32,identity=dict(namespace='/fake_init',can_port='fake_initialization'),
        requires_restore=True,original_kd=KD,kp=KP,anchor=anchor,
        gain_observation=dict(kind='declared_native_output',native_identity=IDENTITY,
                              duration_s=4.,target_kd=WANTED,candidates=candidates))
    if request.param==9:record['motor_velocity_limit']=.02
    path.write_text(json.dumps(record))
    e.record=record;e.path=path;e.held=held
    return e


@pytest.mark.parametrize('launch',[False,True])
def test_declared_recovery_adopts_exact_gain_before_first_guardian_or_send(recovery,launch):
    e=recovery;b=e.Backend(e.workspace,timeout=.6,launch_driver=launch,kp=[30.]*6,kd=[2.]*6,
                            gravity_scale=.89,friction_scale=0.)
    try:
        assert b.kp==KP and b.kd==e.held and b.initial_target==e.nominal
        assert e.guardian_gains and all(v==(KP,e.held) for v in e.guardian_gains+e.gains)
        assert min(t for t,_ in e.guardians)>=1000.19
        assert all(q==e.nominal for _,q in e.commands) and not e.services
        assert json.loads(e.path.read_text())['requires_restore']
    finally:b.close()


@pytest.mark.parametrize('fault',['unknown','changed_target','changed_config','wrong_identity','partial_fields',
                                  'stale','competing','profile','bad_candidates'])
def test_uncertain_declared_recovery_cannot_reach_any_writer(recovery,witness,monkeypatch,fault):
    e=recovery;friction=0.
    if fault=='unknown':e.Backend.native_gains['applied_kd'][4]+=.0003
    elif fault=='changed_target':e.record['anchor']['actuator']=e.nominal[:5]+[.01]
    elif fault=='changed_config':e.record['anchor']['driver_configuration']=dict(e.record['anchor']['driver_configuration'],other=1)
    elif fault=='wrong_identity':witness.valid=False
    elif fault=='partial_fields':e.Backend.native_gains['mit_target_kp']=KP
    elif fault=='stale':e.Backend.problem='stale_control';e.Backend.repair_at=float('inf')
    elif fault=='competing':
        monkeypatch.setattr(e.Backend,'require_exclusive_mit_publisher',lambda self:(_ for _ in ()).throw(RuntimeError('competing producer')))
    elif fault=='profile':friction=.1
    elif fault=='bad_candidates':e.record['gain_observation']['candidates'].pop()
    e.path.write_text(json.dumps(e.record))
    with pytest.raises(TimeoutError):
        e.Backend(e.workspace,timeout=.5,launch_driver=True,kp=[30.]*6,kd=[2.]*6,
                  gravity_scale=.89,friction_scale=friction)
    assert not e.commands and not e.services and not e.guardians
