"""Cold browser/ROS startup, including delayed optional graphics; no hardware."""
import os
import uuid

import numpy as np
import pytest

from piper_control.controller import RobotController
from piper_control.dashboard import create_dashboard
from piper_control.model import RobotModel
from piper_control.ros_bridge import RosBridge
from test_controller import StationaryFeedback
from dashboard_support import dashboard, serve

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_BROWSER') != '1',
                                reason='Opt-in Chromium and isolated DDS workflow')


def test_feedback_and_controls_do_not_wait_for_graphics_modules():
    from playwright.sync_api import sync_playwright, expect
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0, 42)
    backend = StationaryFeedback(); backend.name = 'test'
    controller = RobotController(backend, RobotModel())
    with dashboard(controller) as url, sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=['--no-sandbox'])
        page = browser.new_page()
        pending = []
        page.route('**/viewer.js', lambda route: pending.append(route))
        page.goto(url, wait_until='commit')
        expect(page.locator('#execute-joints')).to_be_enabled(timeout=3000)
        expect(page.locator('#joint-1')).to_have_value('28.65')
        expect(page.locator('#control-readiness')).to_contain_text('已就绪')
        page.wait_for_function("document.getElementById('backend').textContent === 'test'")
        assert pending, 'Viewer should load only after first feedback'
        pending.pop().abort()
        expect(page.locator('#viewer-loading')).to_contain_text('三维模型不可用')
        expect(page.locator('#execute-joints')).to_be_enabled()
        assert not controller.control_lease.snapshot()['active']
        assert backend.commands == [] or all((q == backend.q).all() for q in backend.commands)
        browser.close()


def test_browser_recovers_when_dashboard_starts_before_ros_controller():
    from playwright.sync_api import sync_playwright, expect
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0, 42)
    namespace = '/startup_' + uuid.uuid4().hex
    backend = StationaryFeedback(); backend.name = 'test'
    controller = RobotController(backend, RobotModel())
    bridge = None
    try:
        with serve(create_dashboard(namespace)) as url, sync_playwright() as p:
            browser = p.chromium.launch(headless=True, args=['--no-sandbox'])
            page = browser.new_page()
            page.route('**/viewer.js', lambda route: route.abort())
            page.add_init_script("""window.wsClosed=[];
                const WS=WebSocket; window.WebSocket=class extends WS {
                  constructor(...args) {super(...args);
                    this.addEventListener('close', e=>window.wsClosed.push(e.code));}
                };""")
            page.goto(url, wait_until='commit')
            page.wait_for_function('window.wsClosed.includes(1013)', timeout=3000)
            expect(page.locator('#execute-joints')).to_be_disabled()
            controller.start()
            bridge = RosBridge(controller, namespace=namespace)
            expect(page.locator('#execute-joints')).to_be_enabled(timeout=3000)
            expect(page.locator('#joint-1')).to_have_value('28.65')
            assert not controller.control_lease.snapshot()['active']
            browser.close()
    finally:
        if bridge:
            bridge.close()
        controller.close()


def test_joint_jog_reaches_limit_without_overshoot_and_keeps_inward_direction():
    from playwright.sync_api import sync_playwright, expect
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0, 42)
    backend = StationaryFeedback(); backend.name = 'test'
    backend.q[2] = np.deg2rad(-.2)
    controller = RobotController(backend, RobotModel())
    with dashboard(controller) as url, sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=['--no-sandbox'])
        page = browser.new_page()
        page.route('**/viewer.js', lambda route: route.abort())
        page.goto(url)
        plus = page.get_by_role('button', name='J3 加', exact=True)
        minus = page.get_by_role('button', name='J3 减', exact=True)
        expect(plus).to_be_enabled()
        page.locator('#jog-angle').fill('1')
        with page.expect_response('**/api/movej') as result:
            plus.click()
        assert result.value.status == 200, result.value.text()
        assert controller._plan.positions[-1][2] == 0
        np.testing.assert_array_equal(controller._plan.positions[-1][[0,1,3,4,5]],
                                      np.asarray(backend.q)[[0,1,3,4,5]])
        expect(page.locator('#command-message')).to_contain_text('步长缩短至关节限位')
        # Inject measured arrival and let the task settle with its browser lease.
        with controller._lock:
            backend.q[2] = 0.
        expect(plus).to_be_disabled()
        expect(minus).to_be_enabled()
        with page.expect_response('**/api/movej') as result:
            minus.click()
        assert result.value.status == 200, result.value.text()
        assert controller._plan.positions[-1][2] == pytest.approx(np.deg2rad(-1))
        controller.stop()
        browser.close()


def test_robot_information_retries_without_blocking_telemetry_or_losing_limits():
    from playwright.sync_api import sync_playwright, expect
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0, 42)
    backend = StationaryFeedback(); backend.name = 'test'
    controller = RobotController(backend, RobotModel())
    with dashboard(controller) as url, sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=['--no-sandbox'])
        page = browser.new_page()
        page.route('**/viewer.js', lambda route: route.abort())
        calls = []

        def delayed_information(route):
            calls.append(route)
            if len(calls) == 1:
                route.fulfill(status=504, json={'detail': 'controller still starting'})
            else:
                route.continue_()

        page.route('**/api/info', delayed_information)
        page.goto(url)
        expect(page.locator('#connection-text')).to_have_text('实时连接')
        expect(page.locator('#execute-joints')).to_be_disabled()
        expect(page.locator('#execute-joints')).to_be_enabled(timeout=3000)
        expect(page.get_by_role('button', name='J3 加', exact=True)).to_be_enabled()
        expect(page.locator('#joint-2')).to_have_attribute('max', '0')
        # The independent graphics error may be visible; the recovered info
        # request must no longer leave a stale connection failure notice.
        expect(page.locator('#notice')).not_to_contain_text('无法读取机器人信息')
        assert len(calls) == 2  # Shared info for the form, jogging, and calibration.
        browser.close()


def test_default_joint_motion_recovers_from_outside_retained_motor_hold():
    from playwright.sync_api import sync_playwright, expect
    assert int(os.environ['ROS_DOMAIN_ID']) not in (0, 42)
    backend = StationaryFeedback(); backend.name = 'test'
    backend.q[2] = 0.
    backend.initial_target = list(backend.q)
    backend.initial_target[2] = .003  # Native motor hold beyond output/model zero.
    controller = RobotController(backend, RobotModel())
    with dashboard(controller) as url, sync_playwright() as p:
        browser = p.chromium.launch(headless=True, args=['--no-sandbox'])
        page = browser.new_page()
        page.route('**/viewer.js', lambda route: route.abort())
        page.goto(url)
        expect(page.locator('#execute-joints')).to_be_enabled()
        page.locator('#tab-joints').click()
        expect(page.locator('#joint-2')).to_have_value('0.00')
        page.locator('#joint-0').fill('1')
        with page.expect_response('**/api/movej') as result:
            page.locator('#execute-joints').click()
        assert result.value.status == 200, result.value.text()
        assert result.value.json()['direct_target']
        np.testing.assert_allclose(controller._plan.positions[-1],
                                   [np.deg2rad(1), np.deg2rad(28.65), 0., 0., np.deg2rad(11.46), 0.])
        page.locator('#stop').click()
        browser.close()
