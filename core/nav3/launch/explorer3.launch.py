import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetParameter
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    config = os.path.join(
        get_package_share_directory('nav3'), 'config', 'explorer3.yaml')

    # TARE 需要 /terrain_map 与 /terrain_map_ext，由官方 terrain_analysis /
    # terrain_analysis_ext 产生；这两个节点默认订阅 /state_estimation 与
    # /registered_scan，这里 remap 到现有管线的话题。
    terrain_remaps = [
        ('/state_estimation', '/Odometry'),
        ('/registered_scan', '/cloud_registered'),
        ('/joy', '/joy'),
    ]

    terrain_analysis = Node(
        package='nav3',
        executable='terrain_analysis',
        name='terrainAnalysis',
        output='screen',
        remappings=terrain_remaps,
        parameters=[{
            'scanVoxelSize': 0.05,
            'decayTime': 2.0,
            'noDecayDis': 4.0,
            'clearingDis': 8.0,
            'useSorting': False,
            'quantileZ': 0.25,
            'considerDrop': True,
            'limitGroundLift': False,
            'maxGroundLift': 0.15,
            'clearDyObs': True,
            'minDyObsDis': 0.3,
            'minDyObsAngle': 0.0,
            'minDyObsRelZ': -0.5,
            'absDyObsRelZThre': 0.2,
            'minDyObsVFOV': -16.0,
            'maxDyObsVFOV': 16.0,
            'minDyObsPointNum': 1,
            'noDataObstacle': False,
            'noDataBlockSkipNum': 0,
            'minBlockPointNum': 10,
            'vehicleHeight': 1.5,
            'voxelPointUpdateThre': 100,
            'voxelTimeUpdateThre': 2.0,
            'minRelZ': -2.5,
            'maxRelZ': 1.0,
            'disRatioZ': 0.2,
        }],
    )

    terrain_analysis_ext = Node(
        package='nav3',
        executable='terrain_analysis_ext',
        name='terrainAnalysisExt',
        output='screen',
        remappings=terrain_remaps,
        parameters=[{
            'scanVoxelSize': 0.1,
            'decayTime': 10.0,
            'noDecayDis': 0.0,
            'clearingDis': 30.0,
            'useSorting': False,
            'quantileZ': 0.1,
            'vehicleHeight': 1.5,
            'voxelPointUpdateThre': 100,
            'voxelTimeUpdateThre': 2.0,
            'lowerBoundZ': -2.5,
            'upperBoundZ': 1.0,
            'disRatioZ': 0.1,
            'checkTerrainConn': False,
            'terrainConnThre': 0.5,
            'terrainUnderVehicle': -0.75,
            'ceilingFilteringThre': 2.0,
            'localTerrainMapRadius': 4.0,
        }],
    )

    explorer3 = Node(
        package='nav3',
        executable='explorer3',
        name='tare_planner_node',
        output='screen',
        parameters=[config],
    )

    waypoint_bridge = Node(
        package='nav3',
        executable='waypoint_to_target_bridge',
        output='screen',
    )

    # TARE 消息里的坐标系是 "map"，本工程其余节点用 "camera_init"，数值等价。
    map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'camera_init', '--child-frame-id', 'map'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        SetParameter(name='use_sim_time', value=use_sim_time),
        terrain_analysis,
        terrain_analysis_ext,
        explorer3,
        waypoint_bridge,
        map_tf,
    ])
