import copy
import json
import numpy as np
import pytest
from fastapi.testclient import TestClient

from piper_control.backends.simulation import SimulationBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from piper_control.settings import RuntimeSettings


@pytest.fixture
def robot(tmp_path):
    model = RobotModel()
    backend = SimulationBackend(model, reference_friction_scale=.88)
    c = RobotController(backend, model)
    c._settings = RuntimeSettings(c,tmp_path)
    yield c
    c.close()


def test_settings_validate_whole_change_and_preserve_hold(robot):
    robot.enable()
    before = robot.state()
    values = robot.settings()['values']
    for changes in [
        {'motor.kp':[18.]*6},
        {'compensation.reference_friction_scale':.5,'motor.kp':[18.]*6},
    ]:
        with pytest.raises(RuntimeError,match='Disable motors'):
            robot.configure_settings(changes)
        assert robot.settings()['values']==values
    for changes in [{'compensation.reference_friction_scale':.5,'integral.rate':5.},
                    {'motion.goal_timeout':.1}, {'motor.kp':[1.,2.]},
                    {'motion.stream_timeout':True}, {'motion.stream_timeout':float('nan')},
                    {'compensation.unknown':1.}]:
        with pytest.raises(ValueError): robot.configure_settings(changes)
        assert robot.settings()['values']==values
    result=robot.configure_settings({'compensation.reference_friction_scale':.5},revision=0)
    assert result['revision']==1
    assert robot.state()['target_positions']==before['target_positions']
    assert robot.state()['positions']==before['positions']
    with pytest.raises(RuntimeError,match='refresh'):
        robot.configure_settings({'compensation.reference_friction_scale':.88},revision=0)
    robot.movej(np.array(before['positions'])+[.01,0,0,0,0,0],duration=1)
    with pytest.raises(RuntimeError,match='Stop motion'):
        robot.configure_settings({'compensation.reference_friction_scale':.88})


def test_disabled_gain_update_and_integral_bias_guard(robot):
    result=robot.configure_settings({'motor.kp':[20.]*6,'motor.kd':[2.]*6,'motor.moving_kd':[3.]*6})
    np.testing.assert_equal(robot.backend.kp,[20.]*6)
    np.testing.assert_equal(robot.backend.kd,[2.]*6)
    robot.backend._integral.bias=(.015,0,0,0,0,0)
    with pytest.raises(ValueError,match='retained hold bias'):
        robot.configure_settings({'integral.limit':.01})
    assert robot.backend._integral.bias[0]==.015
    assert result['revision']==1


def test_friction_rise_setting_is_atomic_idle_only_and_retains_hold(robot):
    key = 'compensation.friction_rise_rate'
    robot.enable()
    before = robot.state()
    original = robot.settings()
    assert original['values'][key] == [0.]*6
    for bad in [[.009]*6, [4.001]*6, [True]*6, [float('nan')]*6, [.1]*5]:
        with pytest.raises(ValueError):
            robot.configure_settings({key: bad, 'compensation.reference_friction_scale': .5})
        assert robot.settings()['values'] == original['values']
    rates = [.1, 0., 0., 0., 0., 0.]
    result = robot.configure_settings({key: rates}, revision=original['revision'])
    assert result['values'][key] == rates
    assert robot.state()['target_positions'] == before['target_positions']
    robot.save_settings('rise')
    robot.configure_settings({key: [0.]*6})
    assert robot.restore_settings('rise')['values'][key] == rates
    robot.movej(np.array(before['positions'])+[.01, 0, 0, 0, 0, 0], duration=1)
    with pytest.raises(RuntimeError, match='Stop motion'):
        robot.configure_settings({key: [0.]*6})


def test_save_restore_is_explicit_robot_scoped_and_validates_frames_first(robot,tmp_path):
    robot.enable()
    original=robot.settings()
    target=robot.state()['target_positions']
    robot.save_settings('baseline')
    robot.configure_frames(tool={'position':[0,0,.2],'orientation':[0,0,0,1]})
    robot.configure_settings({'compensation.reference_friction_scale':.5})
    result=robot.restore_settings('baseline',revision=1)
    assert result['values']==original['values']
    assert robot.frames()['tool']==original['frames']['tool']
    assert robot.state()['target_positions']==target
    with pytest.raises(ValueError):robot.save_settings('../other')
    data=json.loads((tmp_path/'baseline.json').read_text())
    data['values']['compensation.reference_friction_scale']=.2
    data['frames']['tool']['orientation']=[0,0,0,0]
    (tmp_path/'broken.json').write_text(json.dumps(data))
    with pytest.raises(ValueError):robot.restore_settings('broken')
    assert robot.settings()['values']==original['values']
    data['identity']['robot']='another_arm'
    (tmp_path/'foreign.json').write_text(json.dumps(data))
    with pytest.raises(ValueError,match='different robot'):robot.load_settings('foreign')


def test_http_configuration_writes_retired_but_profile_export_remains(robot):
    with TestClient(create_app(robot)) as client:
        settings=client.get('/api/settings').json()
        assert settings['fields']['motor.kp']['mode']=='disabled'
        response=client.post('/api/settings',json={'changes':{'motor.kp':[21.]*6},'revision':0})
        assert response.status_code==409 and 'set_parameters_atomically' in response.text
        assert robot.settings()['values']==settings['values']
        assert client.post('/api/settings/save',json={'name':'test'}).json()['saved']=='test'
        assert client.get('/api/settings/profiles/test').json()['values']==settings['values']
        assert client.post('/api/settings/restore',json={'name':'test','revision':0}).status_code==409
        assert client.post('/api/settings',json={'changes':{'motor.kp':[True]*6}}).status_code==409
        assert client.post('/api/settings/save',json={'name':'../escape'}).status_code==422


def test_profiles_preserve_distinct_per_joint_velocity_limits(robot):
    robot.planner.velocity=np.minimum(robot.model.velocity,np.pi)
    robot.save_settings('fast')
    robot.restore_settings('fast')
    assert robot.planner.velocity[0]==pytest.approx(np.pi)
    assert robot.planner.velocity[5]==pytest.approx(3.)
    with pytest.raises(ValueError,match='individual URDF'):
        robot.configure_settings({'motion.joint_velocity':[np.pi]*6})


def test_restore_rejects_profile_changed_after_preview(robot):
    robot.save_settings('shared')
    preview=robot.load_settings('shared')
    robot.configure_settings({'compensation.reference_friction_scale':.5})
    robot.save_settings('shared')
    # A second browser can overwrite the file without changing this browser's
    # desired settings revision; the content itself must also be checked.
    before=robot.settings()
    with pytest.raises(RuntimeError,match='changed since preview'):
        robot.restore_settings('shared',revision=before['revision'],content_hash=preview['content_hash'])
    assert robot.settings()['values']==before['values']
    current=robot.load_settings('shared')
    assert robot.restore_settings('shared',content_hash=current['content_hash'])['accepted']
