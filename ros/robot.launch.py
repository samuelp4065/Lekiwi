"""
Start the servo driver and the arm's 3D model together:

    conda activate ros_env
    ros2 launch ros/robot.launch.py             # the real robot
    ros2 launch ros/robot.launch.py sim:=true   # a simulated arm

robot_state_publisher turns /joint_states into the arm's coordinate frames (/tf) and
publishes the model on /robot_description, which RViz shows (RobotModel display,
"Description Topic" = /robot_description, fixed frame base_link).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    with open(os.path.join(HERE, "so101_simple.urdf")) as f:
        urdf = f.read()
    driver = [sys.executable, os.path.join(HERE, "servo_driver.py")]
    sim = LaunchConfiguration("sim")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false",
                              description="true: a simulated arm instead of the robot"),
        ExecuteProcess(cmd=driver, output="screen", condition=UnlessCondition(sim)),
        ExecuteProcess(cmd=driver + ["--sim"], output="screen", condition=IfCondition(sim)),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
    ])
