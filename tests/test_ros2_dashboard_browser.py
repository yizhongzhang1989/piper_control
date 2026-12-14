"""Rendered dashboard -> actual DDS -> upstream controllers -> simulated plant.

No HTTP/state mocks. Physical-button events use the simulation-only hardware
service; motor motion on a physical arm is a separate explicit commissioning run.
"""

import json
import math
import os
import re
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

from test_ros2_control_ros import controllers, wait_for
import test_ros2_control_ros

runtime = test_ros2_control_ros.runtime

pytestmark = pytest.mark.skipif(
    os.environ.get("PIPER_TEST_ROS2_CONTROL") != "1" or os.environ.get("PIPER_TEST_BROWSER") != "1",
    reason="Explicit isolated DDS and Chromium integration required",
)


def click_request(page, selector, endpoint, *, status=200):
    with page.expect_response(lambda r: r.url.endswith("/api/" + endpoint) and r.request.method == "POST") as received:
        page.locator(selector).click()
    response = received.value
    assert response.status == status, response.text()
    return response.json()


def joints(page, values, duration=0.):
    page.locator('[data-workspace="control"]').click()
    page.locator('#tab-joints').click()
    page.locator('#copy-joints').click()
    for i, value in enumerate(values):
        page.locator(f'#joint-{i}').fill(f'{math.degrees(value):.2f}')
    page.locator('#joint-duration').fill(str(duration))
    return click_request(page, '#execute-joints', 'movej')


def finished(page, client, motion, status="succeeded"):
    from playwright.sync_api import expect
    wait_for(lambda: client.motion(motion['id'])['status'] != 'running', timeout=9.)
    result = client.motion(motion['id'])
    assert result['status'] == status, result
    expect(page.locator('#motion-state')).to_have_text('已完成' if status == 'succeeded' else '已停止', timeout=3000)
    return result


@pytest.fixture
def ui(runtime, tmp_path, request):
    from playwright.sync_api import sync_playwright, expect
    transport, client, port, _, log, _ = runtime
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=['--no-sandbox', '--enable-unsafe-swiftshader'])
        context = browser.new_context(viewport={'width': 1440, 'height': 1100})
        context.tracing.start(screenshots=True, snapshots=True, sources=True)
        page = context.new_page()
        page.set_default_timeout(5000)
        if request.node.name != 'test_read_only_startup_model_and_declared_capabilities':
            # The first case validates actual meshes/WebGL. Keep the viewport
            # hidden for control tests: software-rendered shadows otherwise
            # consume many CPU cores on this headless host. No API is mocked.
            page.add_init_script("document.addEventListener('DOMContentLoaded', () => { document.getElementById('viewport').style.display='none'; });")
        errors, responses = [], []
        page.on('pageerror', lambda error: errors.append(str(error)))
        page.on('response', lambda r: responses.append({'url': r.url, 'status': r.status}) if '/api/' in r.url else None)
        start = time.monotonic()
        page.goto(f'http://127.0.0.1:{port}', wait_until='domcontentloaded')
        expect(page.locator('#connection-text')).to_have_text('实时连接', timeout=5000)
        expect(page.locator('#backend')).to_contain_text('SIMULATION')
        expect(page.locator('#joint-1')).to_have_value('28.65')
        (tmp_path/'browser-startup.json').write_text(json.dumps({'connected_after_s': time.monotonic()-start}))
        try:
            yield page, client, transport, context, port
            assert not errors, errors
        finally:
            if not page.is_closed():
                page.screenshot(path=str(tmp_path/'dashboard.png'), full_page=True)
            (tmp_path/'browser-requests.json').write_text(json.dumps(responses, indent=2))
            (tmp_path/'browser-errors.json').write_text(json.dumps(errors, indent=2))
            context.tracing.stop(path=str(tmp_path/'browser-trace.zip'))
            browser.close()


def test_read_only_startup_model_and_declared_capabilities(ui):
    from playwright.sync_api import expect
    page, client, t, _, _ = ui
    expect(page.locator('#viewer-loading')).to_be_hidden(timeout=10000)
    assert page.locator('#robot-canvas').evaluate('(canvas) => canvas.width > 0 && canvas.height > 0')
    expect(page.locator('#enable')).to_be_enabled()
    expect(page.locator('#execute-joints')).to_be_disabled()
    assert not client.state()['enabled'] and not client.state()['control_lease']['active']
    assert controllers(t)['forward_position_controller'] == 'inactive'
    click_request(page, '#enable', 'enable')
    page.locator('[data-workspace="calibration"]').click()
    expect(page.locator('#calibration-start')).to_be_disabled()
    expect(page.locator('#calibration-readiness')).to_contain_text('不支持')


def test_all_six_joint_targets_timed_trajectory_jog_stop_and_disable(ui):
    from playwright.sync_api import expect
    page, client, t, _, _ = ui
    click_request(page, '#enable', 'enable')
    initial = np.asarray(client.state()['positions'])
    for i in range(6):
        target = np.asarray(client.state()['positions'])
        target[i] += -.025 if i == 2 else .025
        motion = joints(page, target)
        assert motion['direct_target'] and motion['duration'] == 0
        finished(page, client, motion)
        assert abs(client.state()['positions'][i]-initial[i]) > .01
        assert controllers(t)['forward_position_controller'] == 'active'
    motion = joints(page, initial, duration=1.)
    assert not motion['direct_target']
    assert controllers(t)['joint_trajectory_controller'] == 'active'
    finished(page, client, motion)
    page.locator('#tab-jog').click()
    page.locator('#jog-angle').fill('0.5')
    motion = click_request(page, '[data-jog="joint"][data-axis="1"][data-sign="1"]', 'movej')
    finished(page, client, motion)
    target = initial.copy(); target[0] += .2
    motion = joints(page, target, duration=4.)
    expect(page.locator('#execute-joints')).to_be_disabled()
    click_request(page, '#stop', 'stop')
    finished(page, client, motion, 'cancelled')
    held = np.asarray(client.state()['positions'])
    page.wait_for_timeout(250)
    assert np.max(np.abs(np.asarray(client.state()['positions'])-held)) < .003
    motion = joints(page, initial)
    finished(page, client, motion)
    click_request(page, '#disable', 'disable')
    expect(page.locator('#execute-joints')).to_be_disabled()
    click_request(page, '#enable', 'enable')
    expect(page.locator('#execute-joints')).to_be_enabled()


def test_cartesian_line_arc_and_tool_frame_without_hold_jump(ui):
    from playwright.sync_api import expect
    page, client, _, _, _ = ui
    click_request(page, '#enable', 'enable')
    motion = joints(page, [.1, .7, -.8, .2, .3, .1])
    finished(page, client, motion)
    page.locator('#tab-tcp').click(); page.locator('#copy-tcp').click()
    x = float(page.locator('#tcp-p-0').input_value())
    page.locator('#tcp-p-0').fill(str(x+.002))
    motion = click_request(page, '#execute-tcp', 'movel')
    finished(page, client, motion)
    assert abs(client.state()['tcp_pose']['position'][0]-x-.002) < .001
    page.locator('#tab-arc').click(); page.locator('#copy-arc').click()
    x = float(page.locator('#arc-via-0').input_value())
    y = float(page.locator('#arc-via-1').input_value())
    page.locator('#arc-via-0').fill(str(x+.001))
    page.locator('#arc-via-1').fill(str(y+.001))
    page.locator('#arc-target-0').fill(str(x+.002))
    motion = click_request(page, '#execute-arc', 'movec')
    finished(page, client, motion)
    assert abs(client.state()['tcp_pose']['position'][0]-x-.002) < .001
    # Changing a frame while armed must be rejected. Stop explicitly, then
    # check that the transaction leaves the captured hold unchanged.
    page.locator('[data-workspace="frames"]').click()
    page.locator('#reference-current').click()
    click_request(page, '#apply-frames', 'frames', status=409)
    click_request(page, '#stop', 'stop')
    wait_for(lambda: not client.state()['ros2_control']['armed'] and
             not client.state()['ros2_control']['claimed'])
    held = client.state()['target_positions']
    page.locator('#reference-current').click()
    click_request(page, '#apply-frames', 'frames')
    expect(page.locator('#frame-status')).to_contain_text('版本 1')
    np.testing.assert_allclose(client.state()['target_positions'], held, atol=1e-10)
    assert np.linalg.norm(client.state()['tcp_pose_reference']['position']) < .001


def test_parameter_edits_saved_configuration_and_optional_speed_cap(ui):
    from playwright.sync_api import expect
    page, client, _, _, _ = ui
    click_request(page, '#enable', 'enable')
    page.locator('[data-workspace="parameters"]').click()
    page.locator('#settings-categories button').filter(has_text='运动与到位').click()
    caps = page.locator('input[data-parameter="motion.joint_velocity"]')
    expect(caps).to_have_count(6)
    for i in range(6): expect(caps.nth(i)).to_have_value('')
    held = client.state()['target_positions']
    caps.first.fill('0.05')
    settings = click_request(page, '#settings-apply', 'settings')
    assert settings['values']['motion.joint_velocity'][0] == .05
    np.testing.assert_allclose(client.state()['target_positions'], held, atol=1e-10)
    page.locator('#settings-name').fill('browser_cap')
    click_request(page, '#settings-save', 'settings/save')
    caps.first.fill('')
    click_request(page, '#settings-apply', 'settings')
    page.locator('#settings-preview').click()
    expect(caps.first).to_have_value('0.05')
    click_request(page, '#stop', 'stop')
    wait_for(lambda: not client.state()['ros2_control']['armed'])
    click_request(page, '#settings-apply', 'settings/restore')
    target = np.asarray(client.state()['positions']); target[0] += .04
    motion = joints(page, target)
    assert not motion['direct_target'] and motion['duration'] >= 1.
    finished(page, client, motion)


def test_live_impedance_edits_use_atomic_ros_parameters_and_detect_external_changes(ui):
    from playwright.sync_api import expect
    from test_ros2_impedance_parameters import get_parameters, set_parameters
    page, client, t, _, _ = ui
    click_request(page, '#enable', 'enable')
    target = np.asarray(client.state()['positions']); target[0] += .15
    motion = joints(page, target, 4.)
    page.locator('[data-workspace="parameters"]').click()
    damping = page.locator('input[data-parameter="driver.impedance.damping"]')
    expect(damping).to_have_count(6)
    damping.first.fill('9.5')
    expect(page.locator('#settings-apply')).to_be_enabled()
    settings = click_request(page, '#settings-apply', 'settings')
    assert get_parameters(t, ['impedance.damping'])['impedance.damping'][0] == 9.5
    assert client.motion(motion['id'])['status'] == 'running'
    assert controllers(t)['joint_trajectory_controller'] == 'active'
    assert client.settings()['revision'] == settings['revision']
    click_request(page, '#stop', 'stop')
    # An external standard ROS client may tune the same hardware. The browser
    # must refresh rather than silently overwrite values from an old revision.
    assert set_parameters(t, **{'impedance.damping': [2.] * 6}).successful
    wait_for(lambda: t.read()['impedance']['damping'] == [2.] * 6)
    damping.first.fill('8.0')
    click_request(page, '#settings-apply', 'settings', status=409)
    assert get_parameters(t, ['impedance.damping'])['impedance.damping'] == [2.] * 6
    page.locator('#settings-read').click()
    expect(damping.first).to_have_value('2')
    damping.first.fill('8.0')
    click_request(page, '#settings-apply', 'settings')
    assert get_parameters(t, ['impedance.damping'])['impedance.damping'][0] == 8.


def test_physical_button_abort_recover_and_software_freedrive(ui):
    from playwright.sync_api import expect
    from std_srvs.srv import SetBool
    page, client, t, _, _ = ui
    click_request(page, '#enable', 'enable')
    target = list(client.state()['positions']); target[0] += .3
    motion = joints(page, target, 4.)
    button = t.node.create_client(SetBool, 'hardware/simulate_physical_teach', callback_group=t.group)
    assert t.call(button, SetBool.Request(data=True)).success
    expect(page.locator('#control-readiness')).to_contain_text('物理按钮接管中')
    expect(page.locator('#enable')).to_be_disabled()
    expect(page.locator('#freedrive-toggle')).to_be_disabled()
    assert client.motion(motion['id'])['status'] == 'aborted'
    assert t.call(button, SetBool.Request(data=False)).success
    expect(page.locator('#enable')).to_have_text('恢复控制')
    click_request(page, '#freedrive-toggle', 'freedrive')
    expect(page.locator('#freedrive-toggle')).to_have_attribute('aria-pressed', 'true')
    expect(page.locator('#execute-joints')).to_be_disabled()
    click_request(page, '#freedrive-toggle', 'freedrive')
    expect(page.locator('#freedrive-toggle')).to_have_attribute('aria-pressed', 'false')
    target = list(client.state()['positions']); target[0] += .02
    finished(page, client, joints(page, target))


def test_two_browser_sessions_exclude_commands_and_release_on_close(ui):
    from playwright.sync_api import expect
    page, client, _, context, port = ui
    click_request(page, '#enable', 'enable')
    wait_for(lambda: client.state()['control_lease']['active'], timeout=1.)
    owner = client.state()['control_lease']['owner']
    second = context.new_page(); second.goto(f'http://127.0.0.1:{port}')
    expect(second.locator('#connection-text')).to_have_text('实时连接')
    # Another tab must not get a private hardware command bypass.
    second.locator('#freedrive-toggle').click()
    expect(second.locator('#command-message')).to_contain_text('another control session')
    assert client.state()['control_lease']['owner'] == owner
    page.close()
    wait_for(lambda: not client.state()['control_lease']['active'])
    click_request(second, '#freedrive-toggle', 'freedrive')
    expect(second.locator('#freedrive-toggle')).to_have_attribute('aria-pressed', 'true')
    click_request(second, '#freedrive-toggle', 'freedrive')
    second.close()


def test_browser_network_loss_stops_task_and_reconnect_never_replays(ui):
    from playwright.sync_api import expect
    page, client, t, context, _ = ui
    click_request(page, '#enable', 'enable')
    target = list(client.state()['positions']); target[0] += .5
    motion = joints(page, target, 8.)
    context.set_offline(True)
    wait_for(lambda: client.motion(motion['id'])['status'] != 'running', timeout=5.)
    wait_for(lambda: not client.state()['control_lease']['active'], timeout=1.)
    wait_for(lambda: controllers(t)['joint_trajectory_controller'] == 'inactive', timeout=1.)
    wait_for(lambda: max(abs(v) for v in t.read()['velocities']) < .002)
    held = np.asarray(client.state()['positions'])
    held_target = np.asarray(t.read()['target_positions'])
    assert abs(held_target[0]-target[0]) > .2
    context.set_offline(False)
    expect(page.locator('#connection-text')).to_have_text('实时连接', timeout=5000)
    page.wait_for_timeout(300)
    assert np.max(np.abs(np.asarray(client.state()['positions'])-held)) < .003
    np.testing.assert_array_equal(t.read()['target_positions'], held_target)
    target = held.copy(); target[0] += .02
    finished(page, client, joints(page, target))


def test_hardware_fault_is_visible_and_can_be_explicitly_recovered(ui):
    from playwright.sync_api import expect
    page, client, t, _, _ = ui
    click_request(page, '#enable', 'enable')
    t.select('forward_position_controller')
    target = list(t.read()['positions']); target[0] = float('nan')
    from std_msgs.msg import Float64MultiArray
    t.publisher.publish(Float64MultiArray(data=target))
    expect(page.locator('#notice')).to_contain_text('Nonfinite')
    expect(page.locator('#enable')).to_be_enabled()
    expect(page.locator('#enable')).to_have_text('恢复控制')
    click_request(page, '#enable', 'enable')
    expect(page.locator('#notice')).to_be_hidden()
    target = list(client.state()['positions']); target[0] += .02
    finished(page, client, joints(page, target))


def test_dashboard_restart_does_not_stop_an_independent_ros_owner(ui, runtime, tmp_path):
    from playwright.sync_api import expect
    page, client, t, _, port = ui
    _, _, _, _, log, _ = runtime
    pid = int(re.search(r'\[piper_dashboard-\d+\]: process started with pid \[(\d+)\]', log.read_text()).group(1))
    client.acquire_control('independent-application', ttl_s=30.); client.enable()
    target = list(client.state()['positions']); target[0] += .05
    motion = client.movej(target, duration=2.)
    os.kill(pid, signal.SIGTERM)
    expect(page.locator('#connection-text')).not_to_have_text('实时连接', timeout=5000)
    wait_for(lambda: client.motion(motion['id'])['status'] != 'running', log.read_text)
    assert client.motion(motion['id'])['status'] == 'succeeded'
    assert client.state()['control_lease']['owner'] == 'independent-application'
    client.release_control()
    with (tmp_path/'restarted-dashboard.log').open('w') as stream:
        restarted = subprocess.Popen([sys.executable, '-m', 'piper_control.dashboard',
                                      '--namespace', t.namespace, '--port', str(port)],
                                     stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        expect(page.locator('#connection-text')).to_have_text('实时连接', timeout=6000)
        target = list(client.state()['positions']); target[0] += .02
        finished(page, client, joints(page, target))
        page.close()
        wait_for(lambda: not client.state()['control_lease']['active'])
    finally:
        if restarted.poll() is None:
            restarted.send_signal(signal.SIGINT)
            restarted.wait(timeout=8.)
        assert restarted.returncode == 0
