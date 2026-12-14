"""Display existing topics only; does not start a hardware driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _viewer(context):
    args = ['--side', LaunchConfiguration('side').perform(context),
            '--stale-after', LaunchConfiguration('stale_after').perform(context)]
    if LaunchConfiguration('demo').perform(context) == 'true':
        args.append('--demo')
    mapping = LaunchConfiguration('mapping_file').perform(context)
    if mapping:
        args += ['--mapping-file', mapping]
    return [Node(package='rh5dg2_visualization', executable='touch_viewer',
                 name='touch_viewer', arguments=args, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='left', choices=['left', 'right', 'both']),
        DeclareLaunchArgument('demo', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('stale_after', default_value='3.0'),
        DeclareLaunchArgument('mapping_file', default_value=''),
        OpaqueFunction(function=_viewer),
    ])
