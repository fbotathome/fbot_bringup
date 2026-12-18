"""Rebuild the colored point cloud from the compressed images published by a camera
running on another machine (the cameras run as a service on the Jetson).

Outputs (under /<camera>/reconstructed/):
    depth/image_raw   decompressed depth
    color/image_raw   decompressed color (only with compressed_color:=true)
    points            XYZRGB point cloud

Normally included by camera.launch.py (use_remote:=true). Examples:
    ros2 launch fbot_bringup pointcloud_reconstruction.launch.py camera_name:=femtobolt
    ros2 launch fbot_bringup pointcloud_reconstruction.launch.py camera_name:=realsense
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# Depth topic ALIGNED to the color image, relative to /<camera>
DEFAULT_DEPTH_TOPICS = {
    'femtobolt': 'depth/image_raw',                    # with depth_registration:=true
    'realsense': 'aligned_depth_to_color/image_raw',   # with align_depth.enable:=true
}


def launch_setup(context):
    cfg = context.launch_configurations
    cam = cfg['camera_name'].strip('/')
    compressed_color = cfg['compressed_color'].lower() == 'true'
    depth_rel = cfg['depth_topic'].strip('/') or DEFAULT_DEPTH_TOPICS.get(cam)

    if not depth_rel:
        raise RuntimeError(
            f"Unknown aligned depth topic for camera '{cam}'. "
            "Pass depth_topic:=<topic relative to /<camera>>."
        )

    base = f'/{cam}'
    out = f'{base}/reconstructed'

    actions = [
        Node(
            package='image_transport', executable='republish',
            name=f'{cam}_depth_decompress',
            arguments=['compressedDepth', 'raw'],
            remappings=[
                ('in/compressedDepth', f'{base}/{depth_rel}/compressedDepth'),
                ('out', f'{out}/depth/image_raw'),
            ],
        ),
    ]

    if compressed_color:
        actions.append(
            Node(
                package='image_transport', executable='republish',
                name=f'{cam}_color_decompress',
                arguments=['compressed', 'raw'],
                remappings=[
                    ('in/compressed', f'{base}/color/image_raw/compressed'),
                    ('out', f'{out}/color/image_raw'),
                ],
            )
        )
        color_topic = f'{out}/color/image_raw'
    else:
        color_topic = f'{base}/color/image_raw'

    actions.append(
        ComposableNodeContainer(
            name=f'{cam}_reconstruction_container', namespace='',
            package='rclcpp_components', executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzrgbNode',
                    name=f'{cam}_point_cloud_xyzrgb',
                    remappings=[
                        ('rgb/camera_info', f'{base}/color/camera_info'),
                        ('rgb/image_rect_color', color_topic),
                        ('depth_registered/image_rect', f'{out}/depth/image_raw'),
                        ('points', f'{out}/points'),
                    ],
                    parameters=[{
                        'queue_size': 30,
                        'exact_sync': False,
                    }],
                ),
            ],
            output='screen',
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_name', default_value='femtobolt',
            description='Camera name (femtobolt or realsense)'),
        DeclareLaunchArgument(
            'compressed_color', default_value='true',
            description='Use the compressed color (true) or the raw color (false)'),
        DeclareLaunchArgument(
            'depth_topic', default_value='',
            description='Aligned depth topic, relative to the camera (empty = camera default)'),
        OpaqueFunction(function=launch_setup),
    ])
