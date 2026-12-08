"""One config file is shared by native and public entry points."""

from pathlib import Path
import shutil

import pytest
import yaml

from piper_control.configuration import default_config, load_config
from piper_control.launching import commands
from test_launching import options


def test_default_config_and_namespace_do_not_depend_on_cwd(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    path, values = load_config()
    assert path == default_config()
    assert values["id"] == "piper" and values["namespace"] == "/piper"
    for key in ("friction_config", "gravity_config"):
        assert (path.parent / values[key]).is_file()
    argv, _ = commands(options(namespace=""))
    assert argv[argv.index("--ros-namespace") + 1] == "/piper"


def test_explicit_config_selects_identity_and_preserves_relative_models(tmp_path, monkeypatch):
    pytest.importorskip("piper_x_driver")
    from piper_x_driver.configuration import FleetConfig

    shutil.copytree(default_config().parent, tmp_path / "custom robot")
    path = tmp_path / "custom robot/piper.yaml"
    values = yaml.safe_load(path.read_text())
    values.update(id="right", namespace="/piper_right", can_port="testcan0")
    path.write_text(yaml.safe_dump(values))
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("PIPER_CONFIG_DIR", "/does/not/exist")
    argv, _ = commands(options(config="custom robot/piper.yaml", namespace="", backend="hardware"))
    assert argv[argv.index("--config") + 1] == str(path)
    assert argv[argv.index("--ros-namespace") + 1] == "/piper_right"
    fleet = FleetConfig(path)
    arm = fleet.arm("right")
    assert Path(arm.friction_config).is_file() and fleet.friction_model(arm) is not None
    updated = fleet.save_arm(arm, arm.end_effector, .75)
    assert updated.arm("right").gravity_scale == .75
    assert yaml.safe_load(path.read_text())["friction_config"] == values["friction_config"]


def test_missing_explicit_file_never_falls_back_to_default(tmp_path):
    with pytest.raises(FileNotFoundError):
        commands(options(config=str(tmp_path / "missing.yaml")))
