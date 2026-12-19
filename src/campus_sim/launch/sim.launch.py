import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('campus_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(pkg_share, 'worlds', 'umn_campus.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    models_path = os.path.join(pkg_share, 'models')
    rviz_config = os.path.join(pkg_share, 'rviz', 'campus.rviz')

    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        description='Run Gazebo server-only without GUI')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Launch RViz2 with preconfigured campus displays')
    goal_name_arg = DeclareLaunchArgument(
        'goal_name', default_value='',
        description='Place name to navigate to, e.g. "Keller Hall"')

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('rviz')
    goal_name = LaunchConfiguration('goal_name')

    sim_time = {'use_sim_time': True}

    set_gz_resource = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=models_path)

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
        condition=UnlessCondition(headless))

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-s -r {world_path}'}.items(),
        condition=IfCondition(headless))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}], output='screen')

    odom_tf = Node(
        package='campus_sim', executable='odom_tf_broadcaster.py',
        parameters=[sim_time], output='screen')

    lidar_static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0.2', '--y', '0', '--z', '0.35',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'wearer', '--child-frame-id', 'wearer/body/chest_lidar'],
        parameters=[sim_time])

    imu_static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'wearer', '--child-frame-id', 'wearer/body/imu'],
        parameters=[sim_time])

    rviz_node = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
        parameters=[sim_time], condition=IfCondition(use_rviz), output='screen')

    route_planner = Node(
        package='route_planner', executable='route_planner',
        parameters=[{'goal_name': ParameterValue(goal_name, value_type=str)}],
        output='screen')

    guidance = Node(package='guidance', executable='guidance', output='screen')
    audio_cue = Node(package='guidance', executable='audio_cue', output='screen')
    cue_follower = Node(package='guidance', executable='cue_follower', output='screen')

    nav_nodes = TimerAction(
        period=5.0,
        actions=[route_planner, guidance, audio_cue, cue_follower])

    return LaunchDescription([
        headless_arg,
        rviz_arg,
        goal_name_arg,
        set_gz_resource,
        gz_sim_gui,
        gz_sim_headless,
        bridge,
        odom_tf,
        lidar_static_tf,
        imu_static_tf,
        rviz_node,
        nav_nodes,
    ])
