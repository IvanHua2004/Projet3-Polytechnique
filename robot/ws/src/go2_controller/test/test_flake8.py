"""Run flake8 over this package, with the workspace's shared configuration."""

from pathlib import Path

from ament_flake8.main import main_with_errors
import pytest

# src/ament_flake8.ini, the same file every ament_cmake package in this
# workspace passes to ament_flake8(). See the comment in it for the single
# rule it changes. Resolved from __file__ rather than from the working
# directory, because colcon does not promise which one tests run in.
CONFIG_FILE = Path(__file__).resolve().parents[2] / "ament_flake8.ini"


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    rc, errors = main_with_errors(argv=["--config", str(CONFIG_FILE)])
    assert rc == 0, "\n".join(errors)
