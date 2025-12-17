from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明 launch 参数
    map_name = "super_mall.world"
    use_sim_time = 'true'
    x_pose = '0.0'
    y_pose = '0.0'

    # 获取包路径
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_frontier_exploration_sim = get_package_share_directory('frontier_exploration_sim')
    gazebo_launch_file_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')

    # 构建世界文件路径
    world = os.path.join(pkg_frontier_exploration_sim, 'worlds', map_name)

    # TurtleBot3 配置
    TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']
    param_file_name = TURTLEBOT3_MODEL + '.yaml'

    # Gazebo 服务器和客户端
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    # TurtleBot3 状态发布和生成
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_launch_file_dir, 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_launch_file_dir, 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose
        }.items()
    )

    # scan_to_pointcloud 节点
    scan_to_pointcloud_node = Node(
        package='frontier_exploration_sim',
        executable='scan_to_pointcloud',
        name='scan_to_pointcloud',
        output='screen'
    )

    return LaunchDescription([
        gzserver_cmd,
        gzclient_cmd,
        robot_state_publisher_cmd,
        spawn_turtlebot_cmd,
        scan_to_pointcloud_node
    ])