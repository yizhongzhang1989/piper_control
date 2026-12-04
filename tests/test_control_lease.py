import time

import pytest
from fastapi.testclient import TestClient

from piper_control.backends.simulation import SimulationBackend
from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from robot_application_toolkit.control_lease import control_scope


def test_all_transports_obey_lease_and_expiry_holds():
    model = RobotModel()
    controller = RobotController(SimulationBackend(model), model)
    try:
        with TestClient(create_app(controller)) as client:
            assert controller.state()['command_ready'] is False
            client.post('/api/enable').raise_for_status()
            assert controller.state()['command_ready'] is True
            acquired = client.post('/api/control/acquire', json={'owner':'station','ttl_s':0.5})
            acquired.raise_for_status()
            token = acquired.json()['token']
            headers = {'X-Control-Token':token}
            q = controller.state()['positions']
            assert client.post('/api/movej', json={'positions':q}).status_code == 409
            assert client.post('/api/frames', json={'tool':{'position':[0,0,.1], 'orientation':[0,0,0,1]}}).status_code == 409
            # Same entry used by ROS callbacks: no HTTP identity in the ROS thread.
            with pytest.raises(RuntimeError):
                controller.servo_joints(q)
            with client.websocket_connect('/ws/control') as ws:
                ws.send_json({'type':'joints', 'positions':q})
                assert ws.receive_json()['accepted'] is False
            assert client.post('/api/control/renew', json={'ttl_s':0.5}).status_code == 409
            assert client.post('/api/control/renew', json={'ttl_s':0.5}, headers=headers).status_code == 200
            with control_scope(token):
                controller.servo_joints(q)
            # Wait for the real control loop expiration path, never a hardware controller.
            deadline = time.monotonic()+2
            while time.monotonic()<deadline and controller.state()['mode'] != 'idle':
                time.sleep(.02)
            assert controller.state()['mode'] == 'idle'
            time.sleep(.55)
            assert controller.state()['control_lease']['expired']
            assert client.post('/api/movej', json={'positions':q}).status_code == 409
            assert client.post('/api/stop').status_code == 200
            again = client.post('/api/control/acquire', json={'owner':'new','ttl_s':1}).json()
            assert client.post('/api/control/release', headers={'X-Control-Token':again['token']}).status_code == 200
    finally:
        controller.close()
