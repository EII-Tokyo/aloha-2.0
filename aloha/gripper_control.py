"""Follower gripper operating-mode profiles."""

from __future__ import annotations

from collections.abc import Callable
from typing import Any


_FOLLOWER_GRIPPER_PROFILES = {
    "follower_left": ("velocity", 50, 10),
    "follower_right": ("velocity", 0, 0),
}


def configure_follower_gripper_mode(
    follower_name: str,
    follower: Any,
    *,
    set_operating_modes: Callable[..., None],
) -> None:
    """Apply the configured position/current profile for one follower."""
    try:
        profile_type, profile_velocity, profile_acceleration = (
            _FOLLOWER_GRIPPER_PROFILES[follower_name]
        )
    except KeyError as exc:
        raise ValueError(
            f"unsupported follower gripper profile: {follower_name}"
        ) from exc

    set_operating_modes(
        follower,
        "single",
        "gripper",
        "current_based_position",
        profile_type=profile_type,
        profile_velocity=profile_velocity,
        profile_acceleration=profile_acceleration,
    )
