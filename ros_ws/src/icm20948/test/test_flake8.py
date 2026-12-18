"""Run the ROS Python style checks."""

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    result, errors = main_with_errors(argv=[])
    assert result == 0, '\n'.join(errors)
