"""One launch file for BOTH worlds. The only thing that changes in the lab
is the arguments — never the code:

  SIM:   ros2 launch earthwrite_ur_draw draw.launch.py sim:=true \
             word:=HELLO model_path:=$HOME/.../ur5e_pen.xml \
             scene_path:=$HOME/.../scene_drawing.xml

  LAB:   ros2 launch earthwrite_ur_draw draw.launch.py sim:=false \
             word:=HELLO model_path:=$HOME/.../ur5e_pen.xml \
             robot_ip:=192.168.1.102 z_offset:=0.05     # dry run, then 0.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    word = LaunchConfiguration('word')
    model_path = LaunchConfiguration('model_path')
    scene_path = LaunchConfiguration('scene_path')
    robot_ip = LaunchConfiguration('robot_ip')
    z_offset = LaunchConfiguration('z_offset')
    time_scale = LaunchConfiguration('time_scale')

    sim_node = Node(
        package='earthwrite_ur_draw', executable='sim_node', output='screen',
        condition=IfCondition(sim),
        parameters=[{'scene_path': scene_path}])

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ur_robot_driver'), 'launch', 'ur_control.launch.py'])),
        condition=UnlessCondition(sim),
        launch_arguments={
            'ur_type': 'ur5e',
            'robot_ip': robot_ip,
            'headless_mode': 'true',
            'launch_rviz': 'false',
        }.items())

    interactive = LaunchConfiguration('interactive')

    draw = TimerAction(period=6.0, actions=[Node(
        package='earthwrite_ur_draw', executable='draw_trajectory', output='screen',
        condition=UnlessCondition(interactive),
        parameters=[{'model_path': model_path, 'word': word,
                     'z_offset': z_offset, 'time_scale': time_scale}])])

    gui = TimerAction(period=3.0, actions=[Node(
        package='earthwrite_ur_draw', executable='word_gui', output='screen',
        condition=IfCondition(interactive),
        parameters=[{'model_path': model_path,
                     'z_offset': z_offset, 'time_scale': time_scale}])])

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('interactive', default_value='false'),
        DeclareLaunchArgument('word', default_value='HELLO'),
        DeclareLaunchArgument('model_path', default_value='ur5e_pen.xml'),
        DeclareLaunchArgument('scene_path', default_value='scene_drawing.xml'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.102'),
        DeclareLaunchArgument('z_offset', default_value='0.0'),
        DeclareLaunchArgument('time_scale', default_value='1.0'),
        sim_node, driver, draw, gui,
    ])
