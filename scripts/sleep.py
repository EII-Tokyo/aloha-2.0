#!/usr/bin/env python3
"""Safely recover every responsive ALOHA arm to verified sleep."""

import argparse
from pathlib import Path
import signal
import sys
import threading

from aloha.interbotix_service import (
    set_gravity_compensation_with_timeout,
    set_operating_modes_with_timeout,
    torque_enable_with_timeout,
)
from aloha.robot_health import (
    RobotHealthMonitor,
    RobotHealthUnavailable,
    attach_joint_state_subscriptions,
)
from aloha.robot_utils import (
    get_arm_joint_positions,
    load_yaml_file,
)
from aloha.safe_sleep import recover_robots_to_sleep
from aloha.safe_stop import (
    SafeStopController,
    hold_unsafe_until_safe,
    publish_safety_state,
)
from interbotix_common_modules.common_robot.robot import (
    create_interbotix_global_node,
    robot_shutdown,
    robot_startup,
)
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS


SERVICE_TIMEOUT_SECONDS = 2.0
MOVING_TIMEOUT_SECONDS = 0.30
IDLE_TIMEOUT_SECONDS = 0.75


def _expected_joint_state_names(robot) -> set[str]:
    expected = set(robot.arm.group_info.joint_names)
    expected.update(robot.gripper.gripper_info.joint_names)
    if not expected:
        raise ValueError(
            f"{robot.core.robot_name} exposes no joint-state names"
        )
    return expected


def _keyboard_retry_worker(
    controller: SafeStopController,
) -> None:
    for line in sys.stdin:
        if line.strip().lower() == "s":
            controller.request_from_s(wake_main=False)


def _print_report(report) -> None:
    for robot_name, result in report.results.items():
        print(
            f"[safe-sleep] {robot_name}: {result.status.value}; "
            f"{result.reason}"
        )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="sleep",
        description="Move all ALOHA arms to independently verified sleep.",
    )
    parser.add_argument(
        "-a",
        "--all",
        action="store_true",
        default=False,
        help=(
            "Compatibility flag. Safe shutdown always verifies every arm."
        ),
    )
    parser.add_argument(
        "-r",
        "--robot",
        required=True,
        help="Robot configuration such as aloha_stationary.",
    )
    parser.add_argument(
        "--skip-gravity-compensation",
        action="store_true",
        default=False,
        help="Do not request gravity-compensation disable on leaders.",
    )
    parser.add_argument(
        "--fast-sleep",
        action="store_true",
        default=False,
        help=(
            "Deprecated compatibility flag; the 4 second safety floor "
            "is always enforced."
        ),
    )
    args = parser.parse_args(argv)

    base_path = Path(__file__).resolve().parent.parent / "config"
    config = load_yaml_file(
        "robot",
        args.robot,
        base_path,
    ).get("robot", {})
    dt = 1 / config.get("fps", 50)
    node = create_interbotix_global_node("aloha")
    robots = {}
    for arm_config in (
        list(config.get("leader_arms", []))
        + list(config.get("follower_arms", []))
    ):
        name = arm_config["name"]
        print(f"Initializing arm: {name}")
        robots[name] = InterbotixManipulatorXS(
            robot_model=arm_config["model"],
            robot_name=name,
            node=node,
            iterative_update_fk=False,
        )

    robot_startup(node)
    health = RobotHealthMonitor(watchdog_rate_hz=10.0)
    health_subscriptions = attach_joint_state_subscriptions(
        node,
        health,
        {
            name: _expected_joint_state_names(robot)
            for name, robot in robots.items()
        },
    )
    health.start()
    publish_safety_state("RUNNING")

    stop_no_save = threading.Event()
    stop_and_save = threading.Event()
    skip_sleep = threading.Event()
    controller = SafeStopController(
        stop_no_save,
        stop_and_save,
        skip_sleep,
    )
    signal.signal(signal.SIGINT, lambda *_: controller.handle_sigint())
    signal.signal(signal.SIGTERM, lambda *_: controller.handle_sigterm())
    if hasattr(signal, "SIGUSR1"):
        signal.signal(
            signal.SIGUSR1,
            lambda *_: controller.request_from_s(wake_main=False),
        )
    threading.Thread(
        target=_keyboard_retry_worker,
        args=(controller,),
        name="safe-sleep-retry-input",
        daemon=True,
    ).start()
    controller.begin_cleanup()

    try:
        health.wait_for_fresh(
            robots,
            consecutive=3,
            max_age=IDLE_TIMEOUT_SECONDS,
            timeout=2.0,
            stop_requested=lambda: False,
        )
    except RobotHealthUnavailable as exc:
        print(
            "[safe-sleep] 初始健康门未全通过；仍将跳过失联臂并回收"
            f"其余机械臂: {exc}"
        )

    def prepare_robot(robot_name, robot):
        if (
            robot_name.startswith("leader_")
            and not args.skip_gravity_compensation
        ):
            set_gravity_compensation_with_timeout(
                robot,
                False,
                timeout_sec=SERVICE_TIMEOUT_SECONDS,
            )
        set_operating_modes_with_timeout(
            robot,
            "group",
            "arm",
            "position",
            timeout_sec=SERVICE_TIMEOUT_SECONDS,
        )
        torque_enable_with_timeout(
            robot,
            "group",
            "arm",
            True,
            timeout_sec=SERVICE_TIMEOUT_SECONDS,
        )

    def recover():
        return recover_robots_to_sleep(
            robots=robots,
            health=health,
            prepare_robot=prepare_robot,
            read_positions=get_arm_joint_positions,
            dt=dt,
            minimum_seconds=4.0,
            max_joint_speed=0.4,
            moving_timeout=MOVING_TIMEOUT_SECONDS,
            idle_timeout=IDLE_TIMEOUT_SECONDS,
            stop_requested=lambda: False,
            logger=print,
        )

    publish_safety_state("RECOVERY_IN_PROGRESS")
    report = recover()
    _print_report(report)
    if not report.safe_to_stop:
        publish_safety_state("UNSAFE_HOLD", report=report)
        print(
            "[UNSAFE_HOLD] ROS 保持运行。反馈恢复后输入 s 回车，"
            "或发送 SIGUSR1，显式重试。"
        )
        report = hold_unsafe_until_safe(
            controller=controller,
            report=report,
            retry_recovery=recover,
            publish_state=publish_safety_state,
            logger=print,
        )
        _print_report(report)

    publish_safety_state("SAFE_TO_STOP", report=report)
    health.stop()
    robot_shutdown(node)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
