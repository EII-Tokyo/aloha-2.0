import pytest

from aloha.gripper_control import configure_follower_gripper_mode


def capture_configuration(follower_name):
    follower = object()
    calls = []

    configure_follower_gripper_mode(
        follower_name,
        follower,
        set_operating_modes=lambda *args, **kwargs: calls.append(
            (args, kwargs)
        ),
    )

    return follower, calls


def test_left_follower_uses_finite_velocity_profile():
    follower, calls = capture_configuration("follower_left")

    assert calls == [
        (
            (
                follower,
                "single",
                "gripper",
                "current_based_position",
            ),
            {
                "profile_type": "velocity",
                "profile_velocity": 50,
                "profile_acceleration": 10,
            },
        )
    ]


def test_right_follower_preserves_existing_zero_profile():
    follower, calls = capture_configuration("follower_right")

    assert calls == [
        (
            (
                follower,
                "single",
                "gripper",
                "current_based_position",
            ),
            {
                "profile_type": "velocity",
                "profile_velocity": 0,
                "profile_acceleration": 0,
            },
        )
    ]


def test_unknown_follower_is_rejected_before_mode_request():
    calls = []

    with pytest.raises(ValueError, match="unsupported follower"):
        configure_follower_gripper_mode(
            "follower_center",
            object(),
            set_operating_modes=lambda *args, **kwargs: calls.append(
                (args, kwargs)
            ),
        )

    assert calls == []
