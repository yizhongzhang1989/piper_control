"""Constructor ordering regression tests without ROS, CAN, or a robot."""

import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import yaml

import piper_control.backends.hardware as hardware


@pytest.fixture
def startup(tmp_path, monkeypatch):
    folder = tmp_path / "config/arms"
    folder.mkdir(parents=True)
    config = dict(id="test_piper", namespace="/fake_init", can_port="fake_initialization", end_effector="gripper_with_wrench",
                  gravity_scale=1., kp=[17, 16, 15, 4, 3, 3], kd=[5.99, 6.06, 3.16, .53, .3, .08])
    (folder / "arm_2.yaml").write_text(yaml.safe_dump(config))
    clock = SimpleNamespace(now=1000., tick=lambda: None)

    def sleep(dt):
        clock.now += dt
        clock.tick()

    monkeypatch.setattr(hardware, "time", SimpleNamespace(monotonic=lambda: clock.now, sleep=sleep))
    real_open = Path.open
    lock = MagicMock()
    lock.fileno.return_value = 123

    def open_file(path, *args, **kwargs):
        if str(path) == "/tmp/piper_control_fake_initialization.lock":
            return lock
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, "open", open_file)
    monkeypatch.setattr(hardware.fcntl, "flock", lambda *args: None)
    actual = [0., .5, -.5, .2, .2, 0.]
    nominal = [0., .5, -.5, .209, .2, 0.]
    commands, service_calls, guardian_calls, instances = [], [], [], []
    gain_publications, guardian_gains = [], []

    class Backend(hardware.HardwareBackend):
        problem = None
        repair_at = 1000.15
        disabled = False
        native_gains = {}

        def _connect_ros(self):
            instances.append(self)
            self._node = SimpleNamespace(count_publishers=lambda _: 1, destroy_node=lambda: None)
            self._ConfigureArm = SimpleNamespace(Request=SimpleNamespace)
            self._configure_client = object()
            self.control = dict(mode="mit", mit_ready=True, position_hold_on_timeout=True,
                                mit_target=nominal, friction_scale_applied=.88)
            self.tick()
            clock.tick = self.tick

        def tick(self):
            problem = self.problem if clock.now < self.repair_at else None
            self._on_joints(SimpleNamespace(name=[f"joint{i}" for i in range(1, 7)], position=actual,
                                            velocity=[0.] * 6, effort=[0.] * 6))
            self._on_status(SimpleNamespace(
                ctrl_mode=2 if problem == "observer" else 1,
                mode_feedback=1 if problem == "joint_stream" else 6,
                teach_status=2, feedback_age=[.001] * 11,
                err_code=0, arm_status=0, last_error="", motor_enabled=[not self.disabled] * 6,
                motor_enable_valid=[problem != "unknown_enable"] * 6))
            payload = dict(self.control)
            payload.update(self.native_gains)
            if problem == "missing_target":
                payload["mit_target"] = None
            if problem == "mode_disagreement":
                payload["mode"] = "point"
            if problem == "joint_stream":
                payload["mode"] = "joint_stream"
            if problem == "observer":
                payload["mode"] = "observe"
            if problem == "read_only":
                payload["read_only"] = True
            self._on_control(SimpleNamespace(data=json.dumps(payload)))
            if problem == "stale_control":
                self._control_received -= .21

        def command(self, q, dq=None):
            commands.append((clock.now, list(q)))
            gain_publications.append((list(self.kp), list(self.kd)))
            self._last_target = list(q)

        def _take_over_guardian(self):
            guardian_calls.append((clock.now, self.initial_target))
            guardian_gains.append((list(self.kp), list(self.kd)))

        def _call(self, client, request, timeout=5., keepalive=None):
            service_calls.append((clock.now, request.friction_scale))
            # Exercise the actual constructor's friction-profile keepalive path.
            if keepalive:
                keepalive()
            self.control["friction_scale_applied"] = -request.friction_scale - 4.
            self.tick()
            return SimpleNamespace(success=True)

    return SimpleNamespace(Backend=Backend, workspace=folder / "arm_2.yaml", clock=clock, actual=actual,
                           nominal=nominal, commands=commands, services=service_calls,
                           guardians=guardian_calls, instances=instances,
                           gains=gain_publications, guardian_gains=guardian_gains)


@pytest.mark.parametrize("problem", ["unknown_enable", "stale_control", "missing_target", "mode_disagreement", "joint_stream"])
@pytest.mark.parametrize("launch_driver", [False, True])
def test_initialization_waits_before_first_command_and_configuration(startup, problem, launch_driver):
    startup.Backend.problem = problem
    backend = startup.Backend(startup.workspace, timeout=.5, launch_driver=launch_driver, friction_scale=0.)
    try:
        assert backend.initial_target == startup.nominal
        assert backend.read()["enabled"] and backend.read()["command_ready"]
        assert startup.commands  # Includes a real _apply_friction_scale keepalive.
        assert all(t >= startup.Backend.repair_at and q == startup.nominal for t, q in startup.commands)
        assert all(t >= startup.Backend.repair_at for t, _ in startup.services + startup.guardians)
        assert startup.services[0][1] == -4.
    finally:
        backend.close()


@pytest.mark.parametrize("problem", ["unknown_enable", "stale_control", "missing_target", "mode_disagreement", "joint_stream"])
def test_uncertain_handoff_times_out_without_publishing_or_configuring(startup, problem):
    startup.Backend.problem = problem
    startup.Backend.repair_at = float("inf")
    with pytest.raises(TimeoutError, match="Cannot establish initial target"):
        startup.Backend(startup.workspace, timeout=.3, launch_driver=True, friction_scale=0.)
    assert not startup.commands and not startup.services and not startup.guardians
    failed = startup.instances[-1]
    assert failed.initial_target is None and failed._last_target is None
    assert failed._closed


def test_confirmed_disabled_robot_starts_at_measured_position_without_keepalive(startup):
    startup.Backend.disabled = True
    backend = startup.Backend(startup.workspace, timeout=.3, launch_driver=True, friction_scale=0.)
    try:
        assert not backend.read()["enabled"]
        assert backend.initial_target == startup.actual
        assert backend.initial_target != startup.nominal  # Old MIT target belongs to an earlier enabled hold.
        assert not startup.commands
        assert startup.services
    finally:
        backend.close()


@pytest.mark.parametrize('launch_driver', [False, True])
def test_restart_retains_logical_gains_before_every_first_publication(startup, launch_driver):
    held_kp, held_kd = [51., 120., 120., 24., 3., 2.5], [4., 8., 10., .53, .42, .16]
    startup.Backend.native_gains = dict(mit_target_kp=held_kp, mit_target_kd=held_kd,
                                        applied_kp=[100.]*6, applied_kd=[20.]*6)
    backend = startup.Backend(startup.workspace, timeout=.3, launch_driver=launch_driver,
                              kp=[30.]*6, kd=[2.]*6, friction_scale=0.)
    try:
        assert startup.gains and startup.guardian_gains
        assert all(g == (held_kp, held_kd) for g in startup.gains + startup.guardian_gains)
        assert backend.kp == held_kp and backend.kd == held_kd
        assert all(q == startup.nominal for _, q in startup.commands)
    finally:
        backend.close()


@pytest.mark.parametrize('launch_driver', [False, True])
def test_native_start_without_external_target_accepts_null_gain_fields(startup, launch_driver):
    startup.Backend.native_gains = dict(
        mit_target=None, mit_target_kp=None, mit_target_kd=None,
        position_hold_on_timeout=False,
    )
    requested_kp, requested_kd = [30.]*6, [2.]*6
    backend = startup.Backend(startup.workspace, timeout=.3, launch_driver=launch_driver,
                              kp=requested_kp, kd=requested_kd, friction_scale=0.)
    try:
        assert backend.initial_target == startup.actual
        assert backend.kp == requested_kp and backend.kd == requested_kd
        assert startup.guardian_gains and startup.gains
        assert all(g == (requested_kp, requested_kd)
                   for g in startup.gains + startup.guardian_gains)
        assert all(q == startup.actual for _, q in startup.commands)
    finally:
        backend.close()


def test_persistent_hold_with_null_target_and_gains_still_rejects_startup(startup):
    startup.Backend.native_gains = dict(
        mit_target=None, mit_target_kp=None, mit_target_kd=None,
        position_hold_on_timeout=True,
    )
    with pytest.raises(TimeoutError, match='enabled persistent MIT hold has no valid target'):
        startup.Backend(startup.workspace, timeout=.3, friction_scale=0.)
    assert not startup.commands and not startup.guardians and not startup.services


@pytest.mark.parametrize('bad', [None, [], [1.]*5, [True]*6, [float('nan')]*6,
                                  [float('inf')]*6, [-1.]*6, [501.]*6])
@pytest.mark.parametrize('key', ['mit_target_kp', 'mit_target_kd'])
def test_corrupt_retained_gain_snapshot_never_reaches_a_publisher(startup, bad, key):
    startup.Backend.native_gains = dict(mit_target_kp=[30.]*6, mit_target_kd=[2.]*6)
    startup.Backend.native_gains[key] = bad
    with pytest.raises(TimeoutError, match='valid retained MIT gains'):
        startup.Backend(startup.workspace, timeout=.3, launch_driver=True, friction_scale=0.)
    assert not startup.commands and not startup.services and not startup.guardians


def test_partial_gain_telemetry_is_not_treated_as_legacy_driver(startup):
    startup.Backend.native_gains = dict(mit_target_kd=[2.]*6)
    with pytest.raises(TimeoutError, match='valid retained MIT gains'):
        startup.Backend(startup.workspace, timeout=.3, launch_driver=True)
    assert not startup.commands and not startup.guardians


def test_disabled_start_does_not_restore_stale_retained_gains(startup):
    startup.Backend.disabled = True
    startup.Backend.native_gains = dict(mit_target_kp=[99.]*6, mit_target_kd=[9.]*6)
    backend = startup.Backend(startup.workspace, timeout=.3, launch_driver=True,
                              kp=[30.]*6, kd=[2.]*6)
    try:
        assert backend.kp == [30.]*6 and backend.kd == [2.]*6
        assert not startup.commands
    finally:
        backend.close()


def test_pending_damping_intent_disallows_legacy_gain_guess_before_first_send(startup,monkeypatch,tmp_path):
    monkeypatch.setenv('XDG_STATE_HOME',str(tmp_path/'state'))
    folder=tmp_path/'state/piper_control';folder.mkdir(parents=True)
    (folder/'tracking_fake_initialization_holding_damping.json').write_text(json.dumps({'requires_restore':True}))
    with pytest.raises(TimeoutError,match='pending damping recovery requires'):
        startup.Backend(startup.workspace,timeout=.3,launch_driver=True,friction_scale=0.)
    assert not startup.commands and not startup.guardians and not startup.services


@pytest.mark.parametrize('problem', ['observer', 'read_only'])
@pytest.mark.parametrize('launch_driver', [False, True])
@pytest.mark.parametrize('disabled', [False, True])
def test_read_only_feedback_cannot_initialize_command_ownership(startup, problem, launch_driver, disabled):
    startup.Backend.problem = problem
    startup.Backend.repair_at = float('inf')
    startup.Backend.disabled = disabled
    with pytest.raises(TimeoutError, match='read-only driver cannot supply a control handoff'):
        startup.Backend(startup.workspace, timeout=.3, launch_driver=launch_driver, friction_scale=0.)
    assert not startup.commands and not startup.services and not startup.guardians
    assert startup.instances[-1].initial_target is None
    assert startup.instances[-1]._closed


@pytest.mark.parametrize('state', [None, {}, {'phase': 'prepared'}, {'phase': 'uncertain'},
    {'phase': 'running', 'transferred': True, 'interfaces_ready': False},
    {'phase': 'running', 'transferred': 'true', 'interfaces_ready': True}])
@pytest.mark.parametrize('disabled', [False, True])
def test_uncommitted_startup_never_reaches_configure_enable_or_publisher(startup, state, disabled):
    startup.Backend.native_gains = {'controlled_startup': state}
    startup.Backend.disabled = disabled
    with pytest.raises(TimeoutError, match='controlled startup handoff'):
        startup.Backend(startup.workspace, timeout=.3, launch_driver=True, friction_scale=0.)
    assert not startup.commands and not startup.services and not startup.guardians
    assert not startup.instances[-1].read()['command_ready']


def test_committed_startup_retains_target_and_later_native_failure_blocks_readiness(startup):
    transaction = dict(phase='running', transferred=True, interfaces_ready=True, cancel_requested=False,
                       failure='', instance_id='driver-instance', configuration_id='config-revision',
                       operation_id='startup-operation')
    startup.Backend.native_gains = {'controlled_startup': transaction}
    backend = startup.Backend(startup.workspace, timeout=.3, friction_scale=0.)
    try:
        assert backend.initial_target == startup.nominal
        assert backend.read()['command_ready']
        transaction.update(phase='uncertain', failure='foreign CAN writer')
        backend.tick()
        state = backend.read()
        assert not state['command_ready']
        assert 'controlled startup handoff' in state['errors'][0]
    finally:
        backend.close()


def test_plain_backend_monitor_is_passive_and_closes_with_backend(startup, monkeypatch):
    from piper_control.backends import motor_feedback
    receiver = MagicMock()
    receiver.velocity_guard_status.return_value = dict(available=True, armed=False,
                                                       limit_rad_s=None, event=None)
    factory = MagicMock(return_value=receiver)
    monkeypatch.setattr(motor_feedback, 'MotorFeedbackReceiver', factory)
    backend = startup.Backend(startup.workspace, monitor_motor_velocity=True)
    assert backend.initial_target == startup.nominal
    assert startup.commands == [] and startup.services == []
    assert backend.velocity_guard_available and backend.motor_velocity_guard_limit is None
    factory.assert_called_once_with('fake_initialization')
    receiver.configure_velocity_guard.assert_not_called()
    backend.configure_velocity_guard(.05)
    receiver.configure_velocity_guard.assert_called_once_with(.05)
    assert startup.commands == [] and startup.services == []
    backend.close()
    backend.close()
    receiver.close.assert_called_once()


def test_plain_backend_default_never_opens_motor_receiver(startup, monkeypatch):
    from piper_control.backends import motor_feedback
    factory = MagicMock(side_effect=AssertionError('unexpected CAN receiver'))
    monkeypatch.setattr(motor_feedback, 'MotorFeedbackReceiver', factory)
    with pytest.raises(ValueError, match='boolean'):
        startup.Backend(startup.workspace, monitor_motor_velocity=1)
    backend = startup.Backend(startup.workspace)
    try:
        assert not backend.velocity_guard_available
        assert backend.motor_velocity_guard_limit is None
        with pytest.raises(RuntimeError, match='explicitly enabled'):
            backend.configure_velocity_guard(.05)
        factory.assert_not_called()
    finally:
        backend.close()


def test_monitor_is_closed_after_control_handoff_refusal(startup, monkeypatch):
    from piper_control.backends import motor_feedback
    receiver = MagicMock()
    monkeypatch.setattr(motor_feedback, 'MotorFeedbackReceiver', lambda _: receiver)
    startup.Backend.problem = 'read_only'
    startup.Backend.repair_at = float('inf')
    with pytest.raises(TimeoutError):
        startup.Backend(startup.workspace, monitor_motor_velocity=True, timeout=.1)
    receiver.close.assert_called_once()
    assert startup.commands == [] and startup.services == []
