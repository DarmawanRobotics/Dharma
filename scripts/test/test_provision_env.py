"""scripts/provision.sh: the service environment leaves the robot file's choices to the file."""

from __future__ import annotations

from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]


def env_template() -> dict[str, str]:
    """Return the VAR=value lines that provision.sh writes into the service environment."""
    text = (ROOT / 'scripts' / 'provision.sh').read_text()
    body = text[text.index('env_template() {') :]
    body = body[: body.index('\n}\n')]
    return dict(m.groups() for m in re.finditer(r"['\"]([A-Z_]+)=([^'\"]*)['\"]", body))


def test_the_service_environment_leaves_the_estimator_to_the_robot_file():
    # A set ODOMETRY replaces robot.odometry.method on every provisioned robot.
    # Unset or empty: the robot file's method (test_setup_env.py: the template leaves it unset).
    assert env_template().get('ODOMETRY', '') == ''


def test_the_service_environment_leaves_the_namespace_to_the_robot_file():
    # A set ROBOT_NS replaces robot.driver.namespace on every provisioned robot.
    # Unset or empty: the robot file's namespace (test_setup_env.py: the template leaves it unset).
    assert env_template().get('ROBOT_NS', '') == ''
