"""Dashboard workflow against injected physical-button feedback, without hardware."""
import os
import socket
import threading
import time

import pytest
import uvicorn

from piper_control.controller import RobotController
from piper_control.model import RobotModel
from piper_control.server import create_app
from test_physical_teach import ButtonBackend

pytestmark = pytest.mark.skipif(os.environ.get('PIPER_TEST_BROWSER') != '1',
                                reason='Opt-in Chromium workflow')


def test_dashboard_disables_controls_for_button_then_allows_new_freedrive():
    from playwright.sync_api import sync_playwright, expect
    model = RobotModel(); backend = ButtonBackend(model); controller = RobotController(backend, model)
    listener = socket.socket()
    listener.bind(('127.0.0.1', 0))
    port = listener.getsockname()[1]
    server = uvicorn.Server(uvicorn.Config(create_app(controller), log_level='error'))
    thread = threading.Thread(target=lambda: server.run(sockets=[listener]), daemon=True)
    thread.start()
    try:
        deadline = time.monotonic()+5
        while not server.started:
            assert thread.is_alive() and time.monotonic() < deadline
            time.sleep(.01)
        with sync_playwright() as p:
            browser = p.chromium.launch(headless=True, args=['--no-sandbox', '--enable-unsafe-swiftshader'])
            page = browser.new_page()
            page.goto(f'http://127.0.0.1:{port}')
            enable = page.locator('#enable'); freedrive = page.locator('#freedrive-toggle')
            expect(enable).to_be_enabled(); enable.click()
            expect(freedrive).to_be_enabled(); freedrive.click()
            expect(freedrive).to_have_attribute('aria-pressed', 'true')
            with controller._lock:
                backend.press()
            expect(page.locator('#control-readiness')).to_contain_text('物理按钮接管中')
            expect(freedrive).to_be_disabled(); expect(enable).to_be_disabled()
            expect(page.locator('#execute-joints')).to_be_disabled()
            with controller._lock:
                backend.release()
            expect(page.locator('#control-readiness')).to_contain_text('物理拖动已结束')
            expect(enable).to_have_text('恢复控制')
            expect(freedrive).to_be_enabled()
            with page.expect_response('**/api/freedrive') as response:
                freedrive.click()
            assert response.value.status == 200, response.value.text()
            expect(freedrive).to_have_attribute('aria-pressed', 'true')
            assert backend.recoveries == 1
            freedrive.click()
            expect(freedrive).to_have_attribute('aria-pressed', 'false')
            browser.close()
    finally:
        server.should_exit = True
        thread.join(timeout=5)
        listener.close()
