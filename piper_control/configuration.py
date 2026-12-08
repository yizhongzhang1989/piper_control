"""Configuration resources shared by the CLI and ROS launch entry points."""

from importlib.metadata import PackageNotFoundError, distribution
from pathlib import Path
import re

import yaml


def config_directory():
    source = Path(__file__).resolve().parents[1] / "config"
    if (source / "piper.yaml").is_file():
        return source
    try:
        package = distribution("piper-control")
        for file in package.files or ():
            if str(file).endswith("share/piper_control/config/piper.yaml"):
                return Path(package.locate_file(file)).resolve().parent
    except PackageNotFoundError:
        pass
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory("piper_control")) / "config"
        if (installed / "piper.yaml").is_file():
            return installed
    except (ImportError, LookupError):
        pass
    raise FileNotFoundError("Piper config not installed; rebuild or reinstall piper-control")


def default_config():
    return config_directory() / "piper.yaml"


def load_config(path=None):
    """Resolve one explicit file; never search a fleet or choose a robot by index."""
    selected = Path(path or default_config()).expanduser().resolve(strict=True)
    values = yaml.safe_load(selected.read_text())
    if not isinstance(values, dict):
        raise ValueError(f"Invalid Piper configuration: {selected}")
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", str(values.get("namespace", ""))):
        raise ValueError("config namespace must be an absolute ROS namespace")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", str(values.get("id", ""))):
        raise ValueError("config id must be a ROS identifier")
    return selected, values
