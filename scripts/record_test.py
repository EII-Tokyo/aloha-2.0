import argparse
import yaml
import os


def parse_args():	
    """
    解析命令行参数（如任务名、robot类型等）
    输入：无
    返回：argparse.Namespace: 包含所有命令行参数的对象。参数字典
    """
    parser = argparse.ArgumentParser()
    parser.add_argument('--task_name', type=str, required=True)
    parser.add_argument('--robot', type=str, required=True)
    args = parser.parse_args()
    return vars(args)
def load_config(task_name:str, robot:str) -> dict:	
    """
    加载配置文件（robot、task 配置）
    输入：配置文件；
    返回：字典
    """
    config = {}
    # 1. 加载任务配置
    task_config_path = os.path.join('config',"tasks_config.yaml")
    if not os.path.exists(task_config_path):
        raise FileNotFoundError(f'未找到任务配置文件：{task_config_path}')
    with open(task_config_path,'r') as f:
        all_tasks = yaml.safe_load(f)
    if task_name not in all_tasks:
        raise KeyError(f"task name {task_name} is not defined in tasks_config.yaml")
    config["task"] = all_tasks[task_name]

     # 2. 加载 robot 配置
    robot_config_path = os.path.join("config", "robot", f"{robot}.yaml")
    if not os.path.exists(robot_config_path):
        raise FileNotFoundError(f"未找到机器人配置文件: {robot_config_path}")
    with open(robot_config_path, "r") as f:
        config["robot"] = yaml.safe_load(f)

    return config
def initialize_robot():	
    """
    初始化机器人与摄像头接口
    输入：无；
    返回：bool--初始化是否成功
    """
    pass
def move_to_start_pose():	
    """
    控制机器人移动到标准起始姿态
    输入：无；
    返回：bool--是否到起始位置
    """
    pass
def wait_for_user_start():
    """
    等待用户闭合夹爪开始采集
    输入：无
    返回：bool--是否闭合夹爪
    """
    pass

def capture_episode():	
    """主采集循环，采集状态、动作、图像等
    输入：无
    返回：dict-数据字典
    """
    pass
def process_data():	
    """
    压缩图像、格式化数据，准备写文件
    输入：capture_episode()的返回值
    返回：dict-字典
    """
    pass
def save_to_hdf5():	
    """
    将数据写入 HDF5 文件格式
    输入：process_data()的返回值
    返回：文件
    """
    pass
def shutdown():	
    """
    恢复机器人状态、关闭控制器等资源释放
    输入：无
    返回：无
    """
    pass
def handle_errors():	
    """
    处理运行中异常，确保程序不崩溃
    输入：各阶段错误指令
    输出：无
    """
    pass
def main():	
    """
    控制整个流程的主函数
    """
    pass

if __name__ == '__main__':
    args = parse_args()
    print(args)