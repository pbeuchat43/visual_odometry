"""Load the pinned Isaac estimator for one isolated SVO2 experiment."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def launch(context):
    parameters = yaml.safe_load(Path(LaunchConfiguration('preset').perform(context)).read_text())
    if any(parameters[key] is not False for key in (
        'enable_localization_n_mapping', 'localize_on_startup', 'publish_map_to_odom_tf',
        'publish_odom_to_base_tf', 'override_publishing_stamp',
    )):
        raise ValueError('SVO2 comparison requires mapping, estimator TF and stamp override disabled')
    container = ComposableNodeContainer(
        name='estimator_container', namespace='/zed_svo_experiment', package='rclcpp_components',
        executable='component_container', output='screen', composable_node_descriptions=[ComposableNode(
            package='isaac_ros_visual_slam', plugin='nvidia::isaac_ros::visual_slam::VisualSlamNode',
            name='vslam', namespace='/zed_svo_experiment', parameters=[parameters])])
    def container_exited(event, context):
        if context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason='SVO2 estimator container exited'))]

    return [RegisterEventHandler(OnProcessExit(target_action=container, on_exit=container_exited)), container]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('preset'), OpaqueFunction(function=launch)])
