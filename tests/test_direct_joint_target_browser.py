"""Dashboard cap editing and default direct target, using no hardware."""
import os
import time

import numpy as np
import pytest

from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.settings import RuntimeSettings
from test_controller import StationaryFeedback
from dashboard_support import dashboard

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_BROWSER') != '1',
                                reason='Opt-in Chromium workflow')


def test_dashboard_optional_cap_and_default_zero_time(tmp_path):
    from playwright.sync_api import sync_playwright, expect
    b = StationaryFeedback(); b.name = 'test'
    c = RobotController(b, RobotModel()); c._settings = RuntimeSettings(c, tmp_path)
    with dashboard(c) as url:
        with sync_playwright() as p:
            browser = p.chromium.launch(headless=True, args=['--no-sandbox', '--enable-unsafe-swiftshader'])
            page = browser.new_page(); page.goto(url)
            page.locator('[data-workspace="parameters"]').click()
            page.locator('#settings-categories button').filter(has_text='运动与到位').click()
            caps = page.locator('input[data-parameter="motion.joint_velocity"]')
            expect(caps).to_have_count(6)
            for i in range(6): expect(caps.nth(i)).to_have_value('')
            caps.first.fill('0.05')
            with page.expect_response('**/api/settings') as result: page.locator('#settings-apply').click()
            assert result.value.status == 200 and c.planner.velocity_limits[0] == .05
            caps.first.fill('')
            with page.expect_response('**/api/settings') as result: page.locator('#settings-apply').click()
            assert result.value.status == 200 and c.planner.velocity_limits == [None]*6
            page.locator('[data-workspace="control"]').click(); page.locator('#tab-joints').click()
            expect(page.locator('#joint-duration')).to_have_value('0')
            page.locator('#joint-0').fill('20')
            with page.expect_response('**/api/movej') as result: page.locator('#execute-joints').click()
            task = result.value.json()
            assert result.value.status == 200 and task['duration'] == 0 and task['direct_target']
            deadline = time.monotonic()+2
            while time.monotonic()<deadline and abs(b.commands[-1][0]-np.deg2rad(20))>1e-10: time.sleep(.005)
            assert b.commands[-1][0] == pytest.approx(np.deg2rad(20))
            assert c.motion(task['id'])['status'] == 'running'  # Stationary feedback is not arrival.
            page.locator('#stop').click()
            deadline = time.monotonic()+2
            while time.monotonic()<deadline and c.motion(task['id'])['status']=='running': time.sleep(.005)
            assert c.motion(task['id'])['status'] == 'cancelled'
            np.testing.assert_array_equal(b.commands[-1], b.q)
            browser.close()
