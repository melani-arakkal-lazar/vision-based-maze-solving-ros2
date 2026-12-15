"""Start the mission node. Run Gazebo and Cartographer first:

  ros2 launch turtlebot3_gazebo <your_maze_world>.launch.py
  ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
  ros2 launch maze_solver maze.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="maze_solver", executable="mission_node", output="screen",
             parameters=[{"use_sim_time": True, "goal_area_ratio": 0.15}]),
    ])
