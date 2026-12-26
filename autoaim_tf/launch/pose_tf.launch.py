from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def static_tf(name, parent, child, xyz, rpy):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
            "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
            "--frame-id", parent, "--child-frame-id", child,
        ],
    )

def generate_launch_description():
    sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        static_tf("world_to_base", "world", "base_link", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        static_tf("gimbal_to_camera", "gimbal_link", "camera_link",
                  (0.05, 0.0, 0.02), (0.0, 0.0, 0.0)),
        static_tf("camera_to_optical", "camera_link", "camera_optical_frame",
                  (0.0, 0.0, 0.0), (-1.5707963, 0.0, -1.5707963)),
        static_tf("gimbal_to_imu", "gimbal_link", "imu_link",
                  (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        Node(package="autoaim_tf", executable="gimbal_tf", name="gimbal_tf",
             parameters=[{"use_sim_time": ParameterValue(sim_time, value_type=bool)}]),
        Node(package="autoaim_tf", executable="pose_transformer", name="pose_transformer",
             parameters=[{"use_sim_time": ParameterValue(sim_time, value_type=bool)}]),
    ])
