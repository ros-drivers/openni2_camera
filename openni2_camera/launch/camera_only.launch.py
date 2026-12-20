#!/usr/bin/env python3

# Copyright (c) 2020-2023, Michael Ferguson
# All rights reserved.
#
# Software License Agreement (BSD License 2.0)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import launch
import launch_ros.actions
import launch_ros.descriptions
from launch.substitutions import (
    LaunchConfiguration, ThisLaunchFileDir, PathJoinSubstitution, FindPackageShare)
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    namespace_param_name = "namespace"
    namespace = LaunchConfiguration(namespace_param_name)
    namespace_launch_arg = DeclareLaunchArgument(
        namespace_param_name, default_value='openni2_cam',
        description='ROS namespace for the camera driver and its topics.')

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz', default_value='true', choices=['true', 'false'],
        description='Start RViz2 with the OpenNI2 depth image and point cloud displays.')

    tf_prefix_param_name = "tf_prefix"
    tf_prefix = LaunchConfiguration(tf_prefix_param_name)
    tf_prefix_launch_arg = DeclareLaunchArgument(
        tf_prefix_param_name, default_value='',
        description='Prefix for the camera transform frame IDs.')

    color_format_launch_arg = DeclareLaunchArgument(
        'color_format', default_value='RGB888', choices=['YUV422', 'YUYV', 'RGB888'],
        description='Pixel format for the color image topic.')

    always_stream_rgb_launch_arg = DeclareLaunchArgument(
        'always_stream_rgb', default_value='true', choices=['true', 'false'],
        description='Start the RGB stream even when it has no subscribers.')

    container = launch_ros.actions.ComposableNodeContainer(
            name='container',
            namespace=namespace,
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                # Just the driver
                launch_ros.descriptions.ComposableNode(
                    package='openni2_camera',
                    plugin='openni2_wrapper::OpenNI2Driver',
                    name='driver',
                    parameters=[{'depth_registration': True},
                                {'use_device_time': True},
                                {'always_stream_rgb': ParameterValue(
                                    LaunchConfiguration('always_stream_rgb'), value_type=bool)},
                                {'color_format': LaunchConfiguration('color_format')},
                                {'rgb_frame_id': [namespace,"_rgb_optical_frame"]},
                                {'depth_frame_id': [namespace,"_depth_optical_frame"]},
                                {'ir_frame_id': [namespace,"_ir_optical_frame"]},],
                    namespace=namespace,
                    remappings=[('rgb/image_raw', 'rgb_color/image_raw'),
                                ('depth/image_raw', 'depth/image_raw')],
                ),
                launch_ros.descriptions.ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzrgbNode',
                    name='rgb_points',
                    parameters=[{'queue_size': 10}],
                    remappings=[('rgb/image_rect_color', 'rgb_color/image_raw'),
                                ('rgb/camera_info', 'rgb/camera_info'),
                                ('depth_registered/image_rect', 'depth/image_raw'),
                                ('points', 'depth_registered/points')],
                ),
                launch_ros.descriptions.ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzNode',
                    name='depth_points',
                    parameters=[{'queue_size': 10}],
                    remappings=[('image_rect', 'depth/image_raw'),
                                ('camera_info', 'depth/camera_info'),
                                ('points', 'depth/points')],
                ),
            ],
            output='screen',
    )

    rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='openni2_rviz',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('openni2_camera'), 'rviz', 'openni2_camera.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    tfs = IncludeLaunchDescription(
      PythonLaunchDescriptionSource(PathJoinSubstitution([ThisLaunchFileDir(), "tfs.launch.py"])),
      launch_arguments={namespace_param_name: namespace, tf_prefix_param_name: tf_prefix}.items(),
    )

    return launch.LaunchDescription([
      namespace_launch_arg,
      rviz_launch_arg,
      tf_prefix_launch_arg,
      color_format_launch_arg,
      always_stream_rgb_launch_arg,
      container,
      tfs,
      rviz,
    ])
