"""Tampilan RViz: model robot, isi arena, rute, jejak robot, dan status LED.

Jalankan:  ros2 launch ~/sim_track/scripts/viz.launch.py            (ringan, tanpa gambar kamera)
           ros2 launch ~/sim_track/scripts/viz.launch.py camera:=true   (dengan panel kamera atas, lebih berat)
Butuh: robot_scaled_led2.urdf, layout.json, route.csv di ~/sim_track, dan arena*.rviz di ~/sim_track/rviz.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BASE = os.path.expanduser("~/sim_track")


def _setup(context, *args, **kwargs):
    use_camera = LaunchConfiguration("camera").perform(context).lower() in ("1", "true", "yes")
    config = "arena.rviz" if use_camera else "arena_light.rviz"
    with open(os.path.join(BASE, "urdf", "robot_scaled_led2.urdf")) as f:
        urdf = f.read()
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf, "use_sim_time": True}]),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             parameters=[{"use_sim_time": True}]),
        ExecuteProcess(cmd=["python3", os.path.join(BASE, "scripts", "rviz_scene.py"), "--ros-args",
                            "-p", "layout_json:=" + os.path.join(BASE, "worlds", "layout.json"),
                            "-p", "route_csv:=" + os.path.join(BASE, "worlds", "route.csv")],
                       output="screen"),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(BASE, "rviz", config)],
             parameters=[{"use_sim_time": True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="false",
                              description="true = tampilkan panel kamera atas di RViz"),
        OpaqueFunction(function=_setup),
    ])
