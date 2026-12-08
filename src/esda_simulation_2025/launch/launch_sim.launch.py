import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():    

    # Define the input parameters
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_ros2_control = LaunchConfiguration('use_ros2_control', default='true')
    use_lidar = LaunchConfiguration('use_lidar', default='true')
    use_gps = LaunchConfiguration('use_gps', default='true')
    use_fast_lio = LaunchConfiguration('use_fast_lio', default='false')
    world_file = LaunchConfiguration('world_file')
    spawn_x = LaunchConfiguration('spawn_x', default='0.0')
    spawn_y = LaunchConfiguration('spawn_y', default='0.0')
    robot_model = LaunchConfiguration('robot_model', default='robot.urdf.xacro')
    camera_mount = LaunchConfiguration('camera_mount', default='front')
    lidar_mount = LaunchConfiguration('lidar_mount', default='pole_top')
    package_name = 'esda_simulation_2025'
    
    # ROS Controller Files:
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_name),
            'config',
            'my_controllers_2wd.yaml',
        ]
    )

    # Launch robot_state_publisher
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package_name), 'launch', 'rsp.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'use_ros2_control': 'true',
            'use_lidar': use_lidar,
            'use_gps': use_gps,
            'robot_model': robot_model,
            'camera_mount': camera_mount,
            'lidar_mount': lidar_mount
        }.items()
    )

    # EKF (IMU + wheel odom fusion) - the sole publisher of odom->base_link TF.
    # Launched here (not as a bare Node) so it stays in sync with
    # robot_localization_ekf.launch.py if that ever changes.
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package_name), 'launch', 'robot_localization_ekf.launch.py')
        ),
        launch_arguments={'use_gps': use_gps}.items()
    )

    # --- 2) Launch Ignition sim server + client ---
    ign_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.dirname(get_package_share_directory(package_name)) + ':' +
            os.path.join(get_package_share_directory(package_name), 'worlds') + ':' +
            os.path.join(get_package_share_directory(package_name), 'worlds', 'models')
        ]
    )

    ign_resource_path_legacy = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH',
        value=[
            os.path.dirname(get_package_share_directory(package_name)) + ':' +
            os.path.join(get_package_share_directory(package_name), 'worlds') + ':' +
            os.path.join(get_package_share_directory(package_name), 'worlds', 'models')
        ]
    )

    ign_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
          os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py'
          )
        ),
        launch_arguments={
            'gz_args': ['-r ', world_file],
            'verbose': 'true'
        }.items()
    )
    
    
    # --- 4) Spawn the robot_description into Ignition ---
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name",  "my_robot_1",
            "-topic", "robot_description",
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", "0.3",
            "-allow_renaming", "true",
            "--ros-args",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # --- 5) Load and start your controllers ---
    # Controller manager spawners
    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "20",
            "--switch-timeout", "20",
            ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_base_controller',
            '--param-file', robot_controllers,
            '--controller-manager-timeout', '20',
            '--switch-timeout', '20',
            #'--ros-args', '-r', '/diff_drive_base_controller/cmd_vel:=/cmd_vel'
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # --- 6) Set up the Ros Gazebo Bridge ---
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/velodyne_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/cmd_vel@geometry_msgs/msg/Twist[gz.msgs.Twist',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/gps/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/camera/left@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/right@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/left_camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/right_camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/left_camera/depth@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/right_camera/depth@sensor_msgs/msg/Image[gz.msgs.Image'
        ],
        remappings=[
            ('/camera/left', '/camera/left/image_raw'),
            ('/camera/right', '/camera/right/image_raw'),
            ('/camera/depth', '/camera/depth/image_raw'),
            ('/camera/left_camera', '/camera/left_camera/image_raw'),
            ('/camera/right_camera', '/camera/right_camera/image_raw'),
            ('/camera/left_camera/depth', '/camera/left_camera/depth/image_raw'),
            ('/camera/right_camera/depth', '/camera/right_camera/depth/image_raw'),
            ('/velodyne_points/points', '/velodyne_points'),
            # Raw lidar goes to the tilt filter below, which publishes /scan.
            ('/scan', '/scan_raw'),
        ],
        output='screen'
    )
    
    # Drops lidar returns that are the ground seen by a tilted robot (the
    # ramp): /scan_raw -> /scan. Without it the 2D slice meets the ground
    # ~10 m ahead on the ramp and draws a wall across the costmap and map.
    scan_tilt_filter = Node(
        package=package_name,
        executable='scan_tilt_filter.py',
        name='scan_tilt_filter',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Camera frame fixer - remap Gazebo's frame_id to proper TF frame
    camera_frame_fixer = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_frame_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_link', 'my_robot_1/base_link/camera'],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # --- 7) Static TF publishers are handled by robot_state_publisher ---
    # The laser_frame → my_robot_1/base_link/laser_frame transform comes from URDF
    # EKF is included above (ekf_launch) and is the sole odom->base_link
    # publisher; diff_drive_base_controller has enable_odom_tf: false.

    # --- 8) Optional FAST-LIO (side-by-side odometry) ---
    rviz_fast_lio = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare(package_name),
            'config',
            'fast_lio.rviz'
        ])],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_fast_lio)
    )

    fast_lio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package_name), 'launch', 'fast_lio_sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'camera_mount': camera_mount,
            'lidar_mount': lidar_mount,
        }.items(),
        condition=IfCondition(use_fast_lio)
    )

    return LaunchDescription([
      DeclareLaunchArgument('use_sim_time',    default_value='true'),
      DeclareLaunchArgument('use_ros2_control',default_value='true'),
      DeclareLaunchArgument('use_lidar',       default_value='true'),
      DeclareLaunchArgument('use_gps',         default_value='true',
          description='Simulated GPS + navsat_transform; false = waypoints use their map x/y'),
      DeclareLaunchArgument('use_fast_lio',    default_value='false'),
      DeclareLaunchArgument('spawn_x',         default_value='0.0'),
      DeclareLaunchArgument('spawn_y',         default_value='0.0'),
      DeclareLaunchArgument('world_file',      default_value=os.path.join(
          get_package_share_directory(package_name), 'worlds', 'igvc.sdf')),
      DeclareLaunchArgument('robot_model',     default_value='robot.urdf.xacro',
          description='xacro filename under description/ to load (e.g. robot_dual_camera.urdf.xacro)'),
      DeclareLaunchArgument('camera_mount',    default_value='front',
          description='ZED mount point: "front" (low, forward), "pole_top" (on the LiDAR pole) or "top_front" (real robot: bracket in front of the low LiDAR)'),
      DeclareLaunchArgument('lidar_mount',     default_value='pole_top',
          description='LiDAR mount point: "pole_top" (on the mounting pole) or "low" (original, directly on chassis)'),
      rsp,
      ekf_launch,
      ign_resource_path,
      ign_resource_path_legacy,
      bridge,
      scan_tilt_filter,
      camera_frame_fixer,
      ign_launch,
      spawn_entity,
      joint_broad_spawner,
      diff_drive_spawner,
      rviz_fast_lio,
      fast_lio
    ])