"""A retained variable-Kp command must be adopted before ANY startup writer."""
import json

import pytest
from piper_x_driver import _core

from piper_control.backends.retained_gain_observation import stiffness_candidates, stiffness_reduction_candidates
from test_hardware_initialization import startup
from test_declared_gain_initialization import recovery
from test_declared_holding_damping import witness
from test_holding_damping import KP, KD
from test_holding_stiffness import TARGET


@pytest.fixture(params=[3,4])
def stiffness_recovery(recovery,request):
    e=recovery
    target=TARGET if request.param==3 else KP[:3]+[23.]+KP[4:]
    sequence=stiffness_candidates if request.param==3 else stiffness_reduction_candidates
    candidates=sequence(KP,KD,target)
    e.held_kp=candidates[83]['kp']
    e.record.update(schema_version=request.param,motor_velocity_limit=.02)
    e.record['gain_observation'].update(target_kp=target,target_kd=KD,candidates=candidates)
    factors=[_core.adaptive_stiffness_scale(t-q,2.,.08,3.) for t,q in zip(e.nominal,e.actual)]
    e.Backend.native_gains.update(applied_kp=[k*m for k,m in zip(e.held_kp,factors)],
                                 applied_kd=[k*m**.5 for k,m in zip(KD,factors)])
    e.path.write_text(json.dumps(e.record))
    return e


@pytest.mark.parametrize('launch',[False,True])
def test_stiffness_is_adopted_before_guardian_or_configuration(stiffness_recovery,launch):
    e=stiffness_recovery
    b=e.Backend(e.workspace,timeout=.6,launch_driver=launch,kp=[30.]*6,kd=[2.]*6,
                gravity_scale=.89,friction_scale=0.)
    try:
        assert b.kp==e.held_kp and b.kd==KD and b.initial_target==e.nominal
        assert e.guardian_gains and all(v==(e.held_kp,KD) for v in e.guardian_gains+e.gains)
        assert all(q==e.nominal for _,q in e.commands) and not e.services
        assert json.loads(e.path.read_text())['requires_restore']
    finally:b.close()


@pytest.mark.parametrize('fault',['unknown_kp','candidate','guard','identity','target'])
def test_invalid_stiffness_recovery_never_reaches_a_writer(stiffness_recovery,witness,fault):
    e=stiffness_recovery
    if fault=='unknown_kp':e.Backend.native_gains['applied_kp'][4]+=.001
    elif fault=='candidate':e.record['gain_observation']['candidates'].pop()
    elif fault=='guard':e.record['motor_velocity_limit']=.2
    elif fault=='identity':witness.valid=False
    elif fault=='target':e.record['anchor']['actuator'][4]+=.01
    e.path.write_text(json.dumps(e.record))
    with pytest.raises(TimeoutError):
        e.Backend(e.workspace,timeout=.5,launch_driver=True,kp=[30.]*6,kd=[2.]*6,
                  gravity_scale=.89,friction_scale=0.)
    assert not e.commands and not e.services and not e.guardians
