"""A reduction has a separate schema and the same stop/ownership/output guards."""
import copy
import json
import struct

import pytest
from fastapi.testclient import TestClient
from robot_application_toolkit.control_lease import control_scope

from piper_control.backends.retained_gain_observation import stiffness_reduction_candidates
from piper_control.server import create_app
from test_declared_holding_damping import IDENTITY, witness
from test_holding_damping import KP, KD, Q
from test_holding_stiffness import build


TARGET=KP[:3]+[23.]+KP[4:]


@pytest.fixture
def rig(tmp_path,witness):
    e=build(tmp_path)
    # Isolate transaction semantics from the native position-grid discontinuity;
    # the production guard is exercised separately with a nonzero gravity load.
    e.raw.driver['gravity_torque'][3]=0.
    try:yield e
    finally:e.c.close()


def begin(e):
    token=e.c.acquire_control('one-axis-stiffness-reduction',30)['token']
    with control_scope(token):e.c.holding_stiffness_reduction(TARGET,native_identity=IDENTITY)
    return token


def test_reduction_and_explicit_return_preserve_targets_bias_mapping_and_damping(rig):
    e=rig;before=copy.deepcopy((e.c.frames(),e.b.integral.bias,e.b.mapper.offset))
    token=begin(e);intent=json.loads(e.raw.path.read_text())
    assert intent['schema_version']==4 and intent['motor_velocity_limit']==.02
    assert not e.raw.sent
    e.tick(1200)
    assert e.raw.kp==TARGET and e.c._holding_damping.locked and not e.c._holding_damping.active
    assert e.c.state()['holding_damping']['confirmed_kp']==TARGET
    with control_scope(token):e.c.holding_damping(restore=True)
    e.tick(1200)
    assert e.raw.kp==KP and e.raw.kd==KD and not e.c._holding_damping.locked
    assert not e.c.state()['motor_velocity_guard']['armed']
    assert (e.c.frames(),e.b.integral.bias,e.b.mapper.offset)==before
    assert all(v['q']==Q and v['kd']==KD and not any(v['torque']) and not any(v['dq']) for v in e.raw.sent)
    assert all(dict(kp=v['kp'],kd=v['kd']) in intent['gain_observation']['candidates'] for v in e.raw.sent)


@pytest.mark.parametrize('bad',['increase','two_axes','over_ten_percent','over_1p5','too_fast',
                               'unchanged','nan','nonpositive','ambiguous'])
def test_reduction_bounds_reject_before_any_guard_or_writer(rig,bad):
    e=rig;target=TARGET[:];duration=4.
    if bad=='increase':target[3]=25.
    if bad=='two_axes':target[4]=2.9
    if bad=='over_ten_percent':target=KP[:];target[4]=2.69
    if bad=='over_1p5':target[3]=22.49
    if bad=='too_fast':target[3]=22.5;duration=2.
    if bad=='unchanged':target=KP[:]
    if bad=='nan':target[3]=float('nan')
    if bad=='nonpositive':target[3]=0.
    if bad=='ambiguous':target[3]=KP[3]-.0001
    token=e.c.acquire_control('invalid-reduction',30)['token']
    with control_scope(token),pytest.raises(ValueError):
        e.c.holding_stiffness_reduction(target,duration_s=duration,native_identity=IDENTITY)
    assert not e.raw.sent and not e.c.state()['motor_velocity_guard']['armed']
    assert not e.raw.path.exists()


def test_reduction_spike_between_control_ticks_freezes_instead_of_continuing(rig):
    e=rig;begin(e);e.tick(100);held=e.raw.kp[:];count=len(e.raw.sent);t=e.now[0]
    e.receiver.cache.update(0x254,struct.pack('>hhi',21,0,200),t+.001,t+.001)
    e.receiver.cache.update(0x254,struct.pack('>hhi',0,0,200),t+.002,t+.002)
    e.tick(20)
    assert e.c.state()['mode']=='fault' and e.raw.kp==held
    assert e.c.state()['motor_velocity_guard']['event']['velocity_rad_s']==.021
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert all(v['kp']==held for v in e.raw.sent[count:])
    assert json.loads(e.raw.path.read_text())['requires_restore']


def test_reduction_cannot_be_relabelled_as_an_increase_after_restart(rig,tmp_path):
    e=rig;begin(e);e.tick(100);e.c.close()
    record=json.loads(e.raw.path.read_text());record['schema_version']=3
    e.raw.path.write_text(json.dumps(record))
    new=build(tmp_path,e.raw)
    try:
        count=len(new.raw.sent);new.tick(10)
        assert new.c._holding_damping.locked and not new.c._holding_damping.active
        assert len(new.raw.sent)==count and new.c._error
    finally:new.c.close()


def test_reduction_http_is_explicit_and_requires_lease(rig):
    e=rig;client=TestClient(create_app(e.c));body=dict(target_kp=TARGET,native_identity=IDENTITY)
    try:
        assert 'experimental_holding_stiffness_reduction' in client.get('/api/info').json()['capabilities']
        assert client.post('/api/experimental/holding-stiffness-reduction',json=body).status_code==409
        token=e.c.acquire_control('explicit-reduction-http',30)['token'];headers={'X-Control-Token':token}
        assert client.post('/api/experimental/holding-stiffness',json=body,headers=headers).status_code==422
        assert client.post('/api/experimental/holding-stiffness-reduction',json=dict(body,kd=KD),headers=headers).status_code==422
        assert client.post('/api/experimental/holding-stiffness-reduction',json=body,headers=headers).status_code==200
        assert json.loads(e.raw.path.read_text())['schema_version']==4
    finally:client.close()


def test_position_quantization_jump_still_rejects_reduction(rig):
    e=rig;e.raw.driver['gravity_torque'][3]=-.5
    token=e.c.acquire_control('reduction-wire-bound',30)['token']
    with control_scope(token):e.c.holding_stiffness_reduction(KP[:3]+[22.5]+KP[4:],native_identity=IDENTITY)
    e.tick(1200)
    assert e.c._holding_damping.locked and not e.c._holding_damping.active
    assert 'protocol output change exceeded' in e.c.state()['holding_damping']['error']
    assert e.raw.kp[3]>22.5
