"""Cameras for BORIS. The Femto Bolt and the RealSense are plugged into the Jetson and their
drivers run there automatically as the fbot_camera systemd service. This launch never starts
them remotely: a second driver container with the same name kills the running stream.

  ros2 launch fbot_bringup camera.launch.py                          # off the Jetson (default)
  ros2 launch fbot_bringup camera.launch.py reconstruct_realsense:=false
  ros2 launch fbot_bringup camera.launch.py use_remote:=false use_femtobolt:=true   # ON the Jetson only

use_remote:=true (default, any machine but the Jetson): the drivers already run on the Jetson;
only the point cloud reconstruction (pointcloud_reconstruction.launch.py) runs here, publishing
/<camera>/reconstructed/points from the compressed images (reconstruct_femtobolt /
reconstruct_realsense select which ones).
use_remote:=false: start the drivers on THIS machine (use_femtobolt / use_realsense). Only
allowed on the Jetson itself (this is what the service runs).
"""
import os
import socket

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from ament_index_python.packages import get_package_share_directory

# The cameras are physically on the Jetson; the camera drivers may only run there
CAMERA_HOSTNAME = 'jetson'


def validate_camera_config(context):
    hostname = socket.gethostname()
    if (
        context.launch_configurations.get('use_remote', 'true') == 'false'
        and hostname != CAMERA_HOSTNAME
        and (
            context.launch_configurations.get('use_realsense', 'false') == 'true'
            or context.launch_configurations.get('use_femtobolt', 'false') == 'true'
        )
    ):
        # Running the drivers off the Jetson creates a /femtobolt/camera_container with the
        # same name as the one in the Jetson service; the load_node request then lands on the
        # Jetson container, loads a second driver and kills the running Femto stream.
        raise Exception(
            f"Camera drivers can only run on '{CAMERA_HOSTNAME}' (this host is '{hostname}'). "
            "The cameras run as the fbot_camera service on the Jetson: use use_remote:=true here."
        )

    if (
        context.launch_configurations.get('validate_config', 'true') == 'true'
        # use_remote: the drivers already run as a service on the Jetson
        and context.launch_configurations.get('use_remote', 'true') == 'false'
        and context.launch_configurations.get('use_realsense', 'false') == 'false'
        and context.launch_configurations.get('use_femtobolt', 'false') == 'false'
    ):
        raise Exception("All the camera nodes are disabled. Please enable at least one camera node.")


def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            'use_remote',
            default_value='true',
            description='The camera drivers run as a service on the Jetson: only reconstruct the point clouds here. '
                        'false: start the drivers on this machine (Jetson only)'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'reconstruct_femtobolt',
            default_value='true',
            description='With use_remote: reconstruct the Femto Bolt point cloud here'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'reconstruct_realsense',
            default_value='true',
            description='With use_remote: reconstruct the RealSense point cloud here'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'use_realsense',
            default_value='false',
            description='use_remote:=false (Jetson): start the RealSense driver'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'use_femtobolt',
            default_value='false',
            description='use_remote:=false (Jetson): start the Femto Bolt driver'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'validate_config',
            default_value='true',
            description='If should validate the camera configuration (at least one camera should be enabled)'
        )
    )

    realsense_launch_args = {
        # topics /realsense/... like the Femto's /femtobolt/... (orbbec ignores camera_namespace);
        # fbot_recognition config/yolov8_realsense.yaml subscribes to /realsense/color/image_raw
        'camera_namespace': '',
        'camera_name': 'realsense',
        'enable_rgbd': 'true',
        'enable_sync': 'true',
        'align_depth.enable': 'true',
        'enable_color': 'true',
        'enable_depth': 'true',
        'pointcloud.enable': 'false',
    }

    femtobolt_launch_args = {
#        'camera_namespace': 'fbot_vision',
        'camera_name': 'femtobolt',
        'enable_color': 'true',
        'enable_depth': 'true',
        'enable_ir': 'true',
        'depth_registration': 'true',
        'align_mode': 'SW',
        'enable_frame_sync': 'true',
        'enable_point_cloud': 'false',
        'enable_colored_point_cloud': 'false',

        # Resolution (profile confirmed in the driver's list)
        'color_width': '1280',
        'color_height': '720',
        'color_fps': '30',
        'color_format': 'RGB888',
        'depth_width': '640',
        'depth_height': '576',
        'depth_fps': '30',

        # Filters
        'enable_threshold_filter': 'true',
        'threshold_filter_max': '3000',  # was 1500
        'threshold_filter_min': '250',   # was 200, removes very close noise

        'enable_noise_removal_filter': 'true',
        'noise_removal_filter_min_diff': '32',   # was 256
        'noise_removal_filter_max_size': '40',   # was 80

        'enable_spatial_filter': 'true',
        'spatial_filter_magnitude': '2',
        'spatial_filter_alpha': '0.4',           # was 0.5
        'spatial_filter_diff_threshold': '100',   # was 5, BIGGEST IMPACT
        'spatial_filter_radius': '2',            # interpolation radius

        'enable_temporal_filter': 'true',
        'temporal_filter_diff_threshold': '0.1',
        'temporal_filter_weight': '0.3',         # was 0.4, less weight on history

        # Hole filling (the mode value is case-sensitive)
        'enable_hole_filling_filter': 'true',
        'hole_filling_filter_mode': 'FILL_NEAREST',

        'enable_decimate_filter': 'true',
        'decimate_filter_scale_factor': '2',

    }

    # ── Local nodes ────────────────────────────────────────────────────────────

    realsense_local = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ),
        launch_arguments=realsense_launch_args.items(),
        condition=IfCondition(
            PythonExpression([
                "'true' if '", LaunchConfiguration('use_realsense'), "' == 'true' and '",
                LaunchConfiguration('use_remote'), "' == 'false' else 'false'"
            ])
        )
    )

    femtobolt_local = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('orbbec_camera'), 'launch', 'femto_bolt.launch.py')
        ),
        launch_arguments=femtobolt_launch_args.items(),
        condition=IfCondition(
            PythonExpression([
                "'true' if '", LaunchConfiguration('use_femtobolt'), "' == 'true' and '",
                LaunchConfiguration('use_remote'), "' == 'false' else 'false'"
            ])
        )
    )

    # ── Point cloud reconstruction (this machine, cameras on the Jetson) ────────

    pointcloud_reconstruction_launch = os.path.join(
        get_package_share_directory('fbot_bringup'), 'launch', 'pointcloud_reconstruction.launch.py'
    )

    # The drivers run as a service on the Jetson, so with use_remote the reconstruction runs
    # here independently of use_realsense / use_femtobolt (those only start local drivers).

    def reconstruct_condition(camera):
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_remote'), "' == 'true' and '",
            LaunchConfiguration(f'reconstruct_{camera}'), "' == 'true'",
        ]))

    realsense_reconstruction = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pointcloud_reconstruction_launch),
        launch_arguments={'camera_name': 'realsense'}.items(),
        condition=reconstruct_condition('realsense')
    )

    femtobolt_reconstruction = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pointcloud_reconstruction_launch),
        launch_arguments={'camera_name': 'femtobolt'}.items(),
        condition=reconstruct_condition('femtobolt')
    )

    return LaunchDescription([
        *declared_arguments,
        OpaqueFunction(function=validate_camera_config),
        realsense_local,
        femtobolt_local,
        realsense_reconstruction,
        femtobolt_reconstruction,
    ])
