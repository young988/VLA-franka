"""Exercise the installed pylibfranka configuration binding without robot access."""

import pylibfranka
import pytest

from lerobot_robot_franka.backend import _make_async_configuration


@pytest.fixture(autouse=True)
def forbid_robot_connection(monkeypatch):
    def fail_if_connected(*args, **kwargs):
        pytest.fail("SDK configuration tests must not connect to a robot")

    monkeypatch.setattr(pylibfranka, "Robot", fail_if_connected)


def test_default_provides_fr3_nominal_velocities_in_installed_binding():
    configuration = _make_async_configuration(pylibfranka, None, 0.001)

    assert isinstance(configuration, pylibfranka.AsyncPositionControlHandler.Configuration)
    assert configuration.maximum_joint_velocities == pytest.approx([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
    assert configuration.goal_tolerance == pytest.approx(0.001)


def test_explicit_velocity_override_is_preserved_in_installed_binding():
    velocities = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
    configuration = _make_async_configuration(pylibfranka, velocities, 0.002)

    assert configuration.maximum_joint_velocities == pytest.approx(velocities)
    assert configuration.goal_tolerance == pytest.approx(0.002)
