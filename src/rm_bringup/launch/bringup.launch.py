import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
sys.path.append(os.path.join(get_package_share_directory('rm_bringup'), 'launch'))


def generate_launch_description():

    from launch_ros.descriptions import ComposableNode
    from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace
    from launch.actions import TimerAction
    from launch import LaunchDescription

    launch_params_path = os.path.join(
        get_package_share_directory('rm_bringup'), 'config', 'launch_params.yaml')
    with open(launch_params_path, encoding='utf-8') as launch_params_file:
        launch_params = yaml.safe_load(launch_params_file)

    use_external_camera = launch_params.get('use_external_camera', False)
    use_external_serial = launch_params.get('use_external_serial', False)
    use_external_bridge = launch_params.get('use_external_bridge', False)
    rune_enabled = launch_params['rune']
    camera_type = str(launch_params.get('camera', 'mv')).lower()
    target_frame = str(launch_params.get('target_frame', 'odom_vision'))

    # bridge 模式默认接管图像和串口输入，避免和容器内数据源双发布
    enable_internal_camera = (not use_external_camera) and (not use_external_bridge)
    enable_internal_serial = (not use_external_serial) and (not use_external_bridge)

    robot_gimbal_description = Command(['xacro ', os.path.join(
        get_package_share_directory('rm_robot_description'), 'urdf', 'rm_gimbal.urdf.xacro'),
        ' odom_frame:=', target_frame,
        ' xyz:=', launch_params['odom2camera']['xyz'],
        ' rpy:=', launch_params['odom2camera']['rpy']])
    
    robot_navigation_description = Command(['xacro ', os.path.join(
        get_package_share_directory('rm_robot_description'), 'urdf', 'sentry.urdf.xacro')])

    robot_gimbal_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_gimbal_description,
                    'publish_frequency': 1000.0}]
    )
    
    robot_navigation_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_navigation_description,}]
                    # 'publish_frequency': 1000.0}]
    )

    def get_params(name):
        return os.path.join(get_package_share_directory('rm_bringup'), 'config', 'node_params', '{}_params.yaml'.format(name))

    # 图像
    image_node = None
    if enable_internal_camera:
        if launch_params['video_play']:
            image_node  = ComposableNode(
                package='rm_camera_driver',
                plugin='fyt::camera_driver::VideoPlayerNode',
                name='video_player',
                parameters=[get_params('video_player')],
                extra_arguments=[{'use_intra_process_comms': True}]
            )
        elif camera_type == 'hik':
            image_node  = ComposableNode(
                package='hik_camera',
                plugin='hik_camera::HikCameraNode',
                name='camera_driver',
                parameters=[get_params('camera_driver')],
                extra_arguments=[{'use_intra_process_comms': True}]
            )
        elif camera_type in ('mv', 'daheng'):
            image_node  = ComposableNode(
                package='rm_camera_driver',
                plugin='fyt::camera_driver::DahengCameraNode',
                name='camera_driver',
                parameters=[get_params('camera_driver')],
                extra_arguments=[{'use_intra_process_comms': True}]
            )
        else:
            raise ValueError(
                f"Unsupported camera type '{camera_type}'. Expected 'hik', 'mv', or 'daheng'."
            )


    # 串口
    serial_driver_node = None
    if enable_internal_serial:
        if launch_params['virtual_serial']:
            serial_driver_node = Node(
                package='rm_serial_driver',
                executable='virtual_serial_node',
                name='virtual_serial',
                output='both',
                emulate_tty=True,
                parameters=[get_params('virtual_serial'), {'target_frame': target_frame}],
                ros_arguments=['--ros-args', '-p', 'has_rune:=true' if rune_enabled else 'has_rune:=false'],
            )
        else:
            serial_driver_node = Node(
                package='rm_serial_driver',
                executable='rm_serial_driver_node',
                name='serial_driver',
                output='both',
                emulate_tty=True,
                parameters=[get_params('serial_driver'), {'target_frame': target_frame}],
                ros_arguments=['--ros-args', ],
            )

    external_bridge_node = None
    if use_external_bridge:
        external_bridge_node = Node(
            package='rm_bringup',
            executable='external_input_bridge.py',
            name='external_input_bridge',
            output='both',
            emulate_tty=True,
            parameters=[{
                'external_image_topic': launch_params.get('external_image_topic', '/image_raw'),
                'external_camera_info_topic': launch_params.get('external_camera_info_topic', '/camera_info'),
                'external_serial_topic': launch_params.get('external_serial_topic', '/serial/receive'),
                'external_tf_topic': launch_params.get('external_tf_topic', '/tf'),
                'external_compressed_image_topic': launch_params.get('external_compressed_image_topic', '/image_compressed'),
                'external_gimbal_pose_topic': launch_params.get('external_gimbal_pose_topic', '/gimbal_pose'),
                'external_odom_pose_topic': launch_params.get('external_odom_pose_topic', '/odom_pose'),
                'external_camera_pose_topic': launch_params.get('external_camera_pose_topic', '/camera_pose'),
                'external_default_bullet_speed': launch_params.get('external_default_bullet_speed', 25.0),
                'output_odom_frame': target_frame,
                'gimbal_to_camera_xyz': launch_params['odom2camera']['xyz'],
                'gimbal_to_camera_rpy': launch_params['odom2camera']['rpy'],
            }],
        )
        
    # 装甲板识别
    armor_detector_node = ComposableNode(
        package='armor_detector', 
        plugin='fyt::auto_aim::ArmorDetectorNode',
        name='armor_detector',
        parameters=[get_params('armor_detector'), {'target_frame': target_frame}],
        extra_arguments=[{'use_intra_process_comms': True}]
    )
    
    # 装甲板解算
    if launch_params['hero_solver']:
        armor_solver_node = Node(
            package='hero_armor_solver',
            executable='hero_armor_solver_node',
            name='armor_solver',
            output='both',
            emulate_tty=True,
            parameters=[get_params('armor_solver'), {'target_frame': target_frame}],
            ros_arguments=[],
        )
    else:
        armor_solver_node = Node(
            package='armor_solver',
            executable='armor_solver_node',
            name='armor_solver',
            output='both',
            emulate_tty=True,
            parameters=[get_params('armor_solver'), {'target_frame': target_frame}],
            ros_arguments=[],
        )

    # 打符
    rune_detector_node = None
    rune_solver_node = None
    if rune_enabled:
        rune_detector_node = ComposableNode(
            package='rune_detector',
            plugin='fyt::rune::RuneDetectorNode',
            name='rune_detector',
            parameters=[get_params('rune_detector')],
            extra_arguments=[{'use_intra_process_comms': True}]
            )
        rune_solver_node = Node(
            package='rune_solver',
            executable='rune_solver_node',
            name='rune_solver',
            output='both',
            emulate_tty=True,
            parameters=[get_params('rune_solver'), {'target_frame': target_frame}],
            arguments=['--ros-args',],
            )

    # 使用intra cmmunication提高图像的传输速度
    def get_camera_detector_container(*detector_nodes):
        nodes_list = list(detector_nodes)
        if image_node is not None:
            nodes_list.append(image_node)
        container = ComposableNodeContainer(
            name='camera_detector_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=nodes_list,
            output='both',
            emulate_tty=True,
            ros_arguments=['--ros-args', ],
        )
        return TimerAction(
            period=2.0,
            actions=[container],
        )

    # 延迟启动
    delay_serial_node = None
    if serial_driver_node is not None:
        delay_serial_node = TimerAction(
            period=1.5,
            actions=[serial_driver_node],
        )

    delay_external_bridge_node = None
    if external_bridge_node is not None:
        delay_external_bridge_node = TimerAction(
            period=1.0,
            actions=[external_bridge_node],
        )

    delay_armor_solver_node = TimerAction(
        period=2.0,
        actions=[armor_solver_node],
    )
    
    delay_rune_solver_node = None
    if rune_enabled:
        delay_rune_solver_node = TimerAction(
            period=2.0,
            actions=[rune_solver_node],
        )
    
    if rune_enabled:
        cam_detector_node = get_camera_detector_container(armor_detector_node, rune_detector_node)
    else:
        cam_detector_node = get_camera_detector_container(armor_detector_node)

    delay_cam_detector_node = TimerAction(
        period=2.0,
        actions=[cam_detector_node],
        ) 
    
    push_namespace = PushRosNamespace(launch_params['namespace'])
    
    launch_description_list = [
        robot_gimbal_publisher,
        push_namespace,
        delay_cam_detector_node,
        delay_armor_solver_node]

    if delay_external_bridge_node is not None:
        launch_description_list.append(delay_external_bridge_node)

    if delay_serial_node is not None:
        launch_description_list.append(delay_serial_node)
    
    if rune_enabled:
        launch_description_list.append(delay_rune_solver_node)
    
    if launch_params['navigation']:
        launch_description_list.append(robot_navigation_publisher)
    
    return LaunchDescription(launch_description_list)
