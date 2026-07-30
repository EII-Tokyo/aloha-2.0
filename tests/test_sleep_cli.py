import pytest

from aloha.safe_sleep_runtime import (
    build_prepare_robot,
    initialize_ros_context,
    parse_sleep_args,
)


def test_gravity_compensation_is_inactive_by_default():
    args = parse_sleep_args(["--robot", "aloha_stationary"])

    assert args.gravity_compensation_active is False
    assert args.skip_gravity_compensation is False


def test_deprecated_skip_alias_keeps_gravity_inactive():
    args = parse_sleep_args(
        [
            "--robot",
            "aloha_stationary",
            "--skip-gravity-compensation",
        ]
    )

    assert args.gravity_compensation_active is False


def test_conflicting_gravity_flags_are_rejected():
    with pytest.raises(SystemExit):
        parse_sleep_args(
            [
                "--robot",
                "aloha_stationary",
                "--gravity-compensation-active",
                "--skip-gravity-compensation",
            ]
        )


def test_inactive_gravity_never_calls_service():
    calls = []
    prepare = build_prepare_robot(
        gravity_compensation_active=False,
        timeout_seconds=2.0,
        set_gravity=lambda *_args, **_kwargs: pytest.fail(
            "inactive gravity must not create a service client"
        ),
        set_mode=lambda *args, **kwargs: calls.append(
            ("mode", args, kwargs)
        ),
        set_torque=lambda *args, **kwargs: calls.append(
            ("torque", args, kwargs)
        ),
    )

    prepare("leader_left", object())

    assert [call[0] for call in calls] == ["mode", "torque"]


def test_active_gravity_is_disabled_before_mode_and_torque():
    calls = []
    robot = object()
    prepare = build_prepare_robot(
        gravity_compensation_active=True,
        timeout_seconds=2.0,
        set_gravity=lambda *args, **kwargs: calls.append(
            ("gravity", args, kwargs)
        ),
        set_mode=lambda *args, **kwargs: calls.append(
            ("mode", args, kwargs)
        ),
        set_torque=lambda *args, **kwargs: calls.append(
            ("torque", args, kwargs)
        ),
    )

    prepare("leader_left", robot)

    assert [call[0] for call in calls] == [
        "gravity",
        "mode",
        "torque",
    ]
    assert calls[0][1] == (robot, False)


def test_active_gravity_does_not_apply_to_followers():
    prepare = build_prepare_robot(
        gravity_compensation_active=True,
        timeout_seconds=2.0,
        set_gravity=lambda *_args, **_kwargs: pytest.fail(
            "followers do not expose gravity compensation"
        ),
        set_mode=lambda *_args, **_kwargs: None,
        set_torque=lambda *_args, **_kwargs: None,
    )

    prepare("follower_left", object())


def test_ros_context_is_initialized_without_rclpy_signal_handlers():
    calls = []

    initialize_ros_context(
        ok=lambda: False,
        init=lambda **kwargs: calls.append(kwargs),
        no_signal_handlers="NO",
    )

    assert calls == [{"signal_handler_options": "NO"}]


def test_existing_ros_context_is_not_reinitialized():
    initialize_ros_context(
        ok=lambda: True,
        init=lambda **_kwargs: pytest.fail("context already initialized"),
        no_signal_handlers="NO",
    )
