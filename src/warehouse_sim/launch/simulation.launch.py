"""Launch the installed warehouse world and its directional ROS bridges."""

import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_simulation(context):
    """Prepare the installed world and directional bridges; add optional physical fixtures.

    Use a temporary SDF for LiDAR mode without modifying the planner map.
    """
    share = Path(get_package_share_directory("warehouse_sim"))
    model_path = str(share / "models")
    resource_path = os.pathsep.join(
        path for path in (model_path, os.environ.get("IGN_GAZEBO_RESOURCE_PATH", ""))
        if path
    )
    command = ["ign", "gazebo", "-r", "-v", "3"]
    if IfCondition(LaunchConfiguration("headless")).evaluate(context):
        command.append("-s")
    lidar = IfCondition(LaunchConfiguration("lidar")).evaluate(context)
    obstacle = LaunchConfiguration("obstacle_case").perform(context)
    if obstacle not in ("none", "detour", "unreachable"):
        raise ValueError("unknown obstacle_case")
    if obstacle != "none" and not lidar:
        raise ValueError("physical obstacle fixtures require lidar mode")
    world = share / "worlds" / "warehouse.sdf"
    actions = []
    if lidar:
        # Keep the canonical planner map unchanged: the additional physical
        # objects are unknown to the controller, not pre-declared closures.
        temporary = tempfile.TemporaryDirectory(prefix="warehouse-lidar-")
        root = ET.parse(world)
        element = root.find("world")
        plugin = ET.SubElement(element, "plugin", {
            "filename": "libignition-gazebo-sensors-system.so",
            "name": "ignition::gazebo::systems::Sensors"})
        ET.SubElement(plugin, "render_engine").text = "ogre2"
        fixtures = []
        if obstacle in ("detour", "unreachable"):
            fixtures.append((-4.0, -2.0))
        if obstacle == "unreachable":
            fixtures.append((-3.0, -3.0))
        for index, (x, y) in enumerate(fixtures):
            model = ET.SubElement(element, "model", {"name": f"unexpected_box_{index}"})
            ET.SubElement(model, "static").text = "true"
            ET.SubElement(model, "pose").text = f"{x} {y} 0.35 0 0 0"
            link = ET.SubElement(model, "link", {"name": "body"})
            for kind in ("collision", "visual"):
                part = ET.SubElement(link, kind, {"name": kind})
                ET.SubElement(ET.SubElement(ET.SubElement(part, "geometry"), "box"), "size").text = "0.5 0.5 0.7"
                if kind == "visual":
                    mat = ET.SubElement(part, "material")
                    ET.SubElement(mat, "ambient").text = "0.8 0.15 0.12 1"
                    ET.SubElement(mat, "diffuse").text = "0.8 0.15 0.12 1"
        world = Path(temporary.name) / "warehouse.sdf"
        root.write(world, encoding="utf-8", xml_declaration=True)
        actions.append(RegisterEventHandler(OnShutdown(
            on_shutdown=lambda *_: (temporary.cleanup(), [])[-1])))
    command.append(str(world))

    if lidar:
        actions.append(Node(
            package="ros_gz_bridge", executable="parameter_bridge",
            name="warehouse_lidar_bridge",
            arguments=["/warehouse/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan"],
            output="screen"))
    return actions + [
        ExecuteProcess(
            cmd=command,
            output="screen",
            additional_env={"IGN_GAZEBO_RESOURCE_PATH": resource_path},
            on_exit=Shutdown(reason="Gazebo exited"),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="warehouse_bridge",
            parameters=[{"config_file": str(share / "config" / "bridge.yaml")}],

            output="screen",
        ),
    ]


def generate_launch_description():
    """Declare simulation arguments and resolve the world and bridges at launch time."""
    return LaunchDescription([
        DeclareLaunchArgument(
            "headless", default_value="false",
            description="Run only the Gazebo server, without the GUI.",
        ),
        DeclareLaunchArgument("lidar", default_value="false"),
        DeclareLaunchArgument("obstacle_case", default_value="none"),
        OpaqueFunction(function=launch_simulation),
    ])
