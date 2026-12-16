from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    driver_launch = PathJoinSubstitution([
        FindPackageShare('depthai_ros_driver_v3'),
        'launch',
        'driver.launch.py'
    ])

    params_file = PathJoinSubstitution([
        FindPackageShare('oakd_vo'),
        'config',
        'oakd_rgbd.yaml'
    ])

    oak_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(driver_launch),
        launch_arguments={
            'name': 'oak',
            'camera_model': LaunchConfiguration('camera_model'),
            'model_selection': 'auto',
            'override_cam_model': 'false',
            'params_file': params_file,
            'publish_tf_from_calibration': 'true',
            'use_rviz': 'false',
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_model',
            default_value='OAK-D',
            description='Robot description model for standard OAK-D'
        ),
        oak_driver,
    ])
