from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("xnero_workstation_description"))
    urdf = (share / "urdf/nero/xhand_nero_description.urdf").read_text(encoding="utf-8")
    for group, owner in (
        ("nero", "nero_description"),
        ("connector", "xnero_workstation_description"),
        ("left_hand", "xhand_description"),
        ("right_hand", "xhand_description"),
    ):
        relative = f"meshes/nero/{group}/"
        urdf = urdf.replace(f"package://robot_description/{relative}", f"package://{owner}/{relative}")
    rviz = share / "rviz/xhand_nero.rviz"
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": urdf}],
        ),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(rviz)], output="screen"),
    ])
