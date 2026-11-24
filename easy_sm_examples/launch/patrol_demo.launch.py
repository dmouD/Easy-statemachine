from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch standalone Nav2 stub server alongside patrol_demo_node."""
    nav2_action_name_arg = DeclareLaunchArgument(
        "nav2_action_name",
        default_value="navigate_to_pose",
        description="NavigateToPose action name shared by stub server and patrol node",
    )
    auto_start_arg = DeclareLaunchArgument(
        "auto_start_patrol",
        default_value="true",
        description="Whether patrol_demo_node automatically starts patrolling on startup",
    )

    nav2_stub_node = Node(
        package="easy_sm_examples",
        executable="nav2_stub_server_node",
        name="nav2_stub_server_node",
        output="screen",
        parameters=[
            {
                "action_name": LaunchConfiguration("nav2_action_name"),
                "step_delay_ms": 250,
                "total_steps": 5,
            }
        ],
    )

    patrol_node = Node(
        package="easy_sm_examples",
        executable="patrol_demo_node",
        name="patrol_demo_node",
        output="screen",
        parameters=[
            {
                "use_nav2_stub": False,
                "nav2_action_name": LaunchConfiguration("nav2_action_name"),
                "auto_start_patrol": LaunchConfiguration("auto_start_patrol"),
                "tick_rate_hz": 20.0,
            }
        ],
    )

    return LaunchDescription(
        [
            nav2_action_name_arg,
            auto_start_arg,
            nav2_stub_node,
            patrol_node,
        ]
    )
