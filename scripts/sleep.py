#!/usr/bin/env python3

from aloha.robot_utils import (
    sleep_arms,
    torque_on,
    disable_gravity_compensation,
    load_yaml_file,
)
import argparse
from interbotix_common_modules.common_robot.robot import (
    create_interbotix_global_node,
    robot_shutdown,
    robot_startup,
)
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from pathlib import Path
from typing import Dict, Sequence
import rclpy


def main() -> None:
    """
    Main function to parse command-line arguments, initialize robot configurations,
    and send selected robots to their sleep positions.
    """
    # Parse command-line arguments
    argparser = argparse.ArgumentParser(
        prog='sleep',
        description='Sends arms to their sleep poses',
    )
    argparser.add_argument(
        '-a', '--all',
        help='If set, also sleeps leader arms',
        action='store_true',
        default=False,
    )
    argparser.add_argument(
        '-r', '--robot',
        required=True,
        help='Specify the robot configuration to use: aloha_solo, aloha_stationary, or aloha_mobile.'
    )
    argparser.add_argument(
        '--skip-gravity-compensation',
        help='Skip gravity compensation operations (useful when gravity compensation is not enabled)',
        action='store_true',
        default=False,
    )
    argparser.add_argument(
        '--fast-sleep',
        help='Use faster sleep movement (2.0 seconds instead of default 5.0 seconds)',
        action='store_true',
        default=False,
    )
    args = argparser.parse_args()

    # Load robot configuration
    robot_base = args.robot

    base_path = Path(__file__).resolve().parent.parent / "config"

    config = load_yaml_file('robot', robot_base, base_path).get('robot', {})

    # Calculate time step for movement based on FPS from config
    dt = 1 / config.get('fps', 50)

    # Create a global ROS node
    node = create_interbotix_global_node('aloha')

    # Dictionary to store robots
    robots: Dict[str, InterbotixManipulatorXS] = {}

    # Initialize leader arms
    for leader in config.get('leader_arms', []):
        print(f"Initializing leader arm: {leader['name']}")
        robots[leader['name']] = InterbotixManipulatorXS(
            robot_model=leader['model'],
            robot_name=leader['name'],
            node=node,
            iterative_update_fk=False,
        )

    # Initialize follower arms
    for follower in config.get('follower_arms', []):
        print(f"Initializing follower arm: {follower['name']}")
        robots[follower['name']] = InterbotixManipulatorXS(
            robot_model=follower['model'],
            robot_name=follower['name'],
            node=node,
            iterative_update_fk=False,
        )

    # Perform robot startup actions
    robot_startup(node)

    # Disable gravity compensation for leader arms (only if not skipped)
    if not args.skip_gravity_compensation:
        for name, bot in robots.items():
            if 'leader' in name:
                try:
                    disable_gravity_compensation(bot)
                    print(f"Successfully disabled gravity compensation for {name}")
                except Exception as e:
                    print(f"Warning: Could not disable gravity compensation for {name}: {e}")
                    print("This is normal if gravity compensation is not enabled")
    else:
        print("Skipping gravity compensation operations as requested")

    # Determine which bots to put to sleep (all if '--all' flag is set, else only followers)
    bots_to_sleep: Sequence[InterbotixManipulatorXS] = (
        list(robots.values()) if args.all else [
            bot for name, bot in robots.items() if 'follower' in name]
    )

    # Enable torque on selected bots
    for bot in bots_to_sleep:
        torque_on(bot)

    # Move selected bots to their sleep positions
    # ★ 根据参数选择sleep速度
    moving_time = 2.0 if args.fast_sleep else 5.0
    print(f"Sleep movement time: {moving_time} seconds")
    sleep_arms(bots_to_sleep, home_first=True, dt=dt, moving_time=moving_time)

    # 打印休眠后的关节角度
    print_final_joint_positions(robots)

    # Perform robot shutdown actions
    robot_shutdown(node)


def print_final_joint_positions(robots):
    """打印所有机器人的最终关节角度"""
    import numpy as np
    
    joint_names = ["waist", "shoulder", "elbow", "forearm", "wrist_angle", "wrist_rotate", "gripper1", "gripper2", "gripper"]
    
    print("\n=== 休眠后的关节角度 ===")
    for robot_name, robot in robots.items():
        try:
            # 获取当前关节位置
            current_positions = robot.core.joint_states.position
            
            print(f"\n{robot_name} 机器人休眠位置:")
            # 显示所有可用的关节
            for i, position in enumerate(current_positions):
                if i < len(joint_names):
                    joint_name = joint_names[i]
                else:
                    joint_name = f"joint_{i}"
                
                degrees = np.degrees(position)
                print(f"  {joint_name:12}: {position:8.4f} rad ({degrees:6.2f}°)")
        except Exception as e:
            print(f"无法获取 {robot_name} 的关节角度: {e}")


if __name__ == "__main__":
    main()
