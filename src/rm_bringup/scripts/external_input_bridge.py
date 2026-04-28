#!/usr/bin/env python3

import copy
import math
from typing import Optional, Tuple

import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rm_interfaces.msg import SerialReceiveData
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


def _normalize_quaternion(quaternion: np.ndarray) -> np.ndarray:
    norm = np.linalg.norm(quaternion)
    if norm < 1e-9:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return quaternion / norm


def _quaternion_multiply(lhs: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = lhs
    x2, y2, z2, w2 = rhs
    return np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ], dtype=float)


def _quaternion_conjugate(quaternion: np.ndarray) -> np.ndarray:
    return np.array([
        -quaternion[0],
        -quaternion[1],
        -quaternion[2],
        quaternion[3],
    ], dtype=float)


def _rotate_vector(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    vector_quaternion = np.array([vector[0], vector[1], vector[2], 0.0], dtype=float)
    rotated = _quaternion_multiply(
        _quaternion_multiply(quaternion, vector_quaternion),
        _quaternion_conjugate(quaternion),
    )
    return rotated[:3]


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    half_roll = roll * 0.5
    half_pitch = pitch * 0.5
    half_yaw = yaw * 0.5

    sr = math.sin(half_roll)
    cr = math.cos(half_roll)
    sp = math.sin(half_pitch)
    cp = math.cos(half_pitch)
    sy = math.sin(half_yaw)
    cy = math.cos(half_yaw)

    return _normalize_quaternion(np.array([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ], dtype=float))


def _euler_from_quaternion(quaternion: np.ndarray) -> Tuple[float, float, float]:
    x, y, z, w = _normalize_quaternion(quaternion)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _compose_transform(
    first_translation: np.ndarray,
    first_quaternion: np.ndarray,
    second_translation: np.ndarray,
    second_quaternion: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    composed_translation = first_translation + _rotate_vector(first_quaternion, second_translation)
    composed_quaternion = _normalize_quaternion(
        _quaternion_multiply(first_quaternion, second_quaternion)
    )
    return composed_translation, composed_quaternion


def _invert_transform(
    translation: np.ndarray,
    quaternion: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    inverted_quaternion = _quaternion_conjugate(_normalize_quaternion(quaternion))
    inverted_translation = -_rotate_vector(inverted_quaternion, translation)
    return inverted_translation, inverted_quaternion


class ExternalInputBridge(Node):
    def __init__(self) -> None:
        super().__init__('external_input_bridge')

        self.bridge = CvBridge()
        self.sensor_qos = qos_profile_sensor_data
        self.tf_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )

        self.output_odom_frame = self.declare_parameter('output_odom_frame', 'odom_vision').value
        self.output_gimbal_frame = self.declare_parameter('output_gimbal_frame', 'gimbal_link').value
        self.output_camera_frame = self.declare_parameter(
            'output_camera_frame',
            'camera_optical_frame',
        ).value
        self.output_serial_topic = self.resolve_topic_name('serial/receive')
        self.output_image_topic = self.resolve_topic_name('image_raw')
        self.output_camera_info_topic = self.resolve_topic_name('camera_info')
        self.output_tf_topic = '/tf'

        self.external_image_topic = self.declare_parameter('external_image_topic', '/image_raw').value
        self.external_compressed_image_topic = self.declare_parameter(
            'external_compressed_image_topic',
            '/image_compressed',
        ).value
        self.external_camera_info_topic = self.declare_parameter(
            'external_camera_info_topic',
            '/camera_info',
        ).value
        self.external_serial_topic = self.declare_parameter(
            'external_serial_topic',
            '/serial/receive',
        ).value
        self.external_tf_topic = self.declare_parameter('external_tf_topic', '/tf').value
        self.external_gimbal_pose_topic = self.declare_parameter(
            'external_gimbal_pose_topic',
            '/gimbal_pose',
        ).value
        self.external_odom_pose_topic = self.declare_parameter(
            'external_odom_pose_topic',
            '/odom_pose',
        ).value
        self.external_camera_pose_topic = self.declare_parameter(
            'external_camera_pose_topic',
            '/camera_pose',
        ).value
        self.external_default_bullet_speed = float(
            self.declare_parameter('external_default_bullet_speed', 25.0).value
        )
        self.gimbal_to_camera_xyz = self._parse_vector_parameter('gimbal_to_camera_xyz')
        self.gimbal_to_camera_rpy = self._parse_vector_parameter('gimbal_to_camera_rpy')

        optical_quaternion = _quaternion_from_rpy(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        camera_mount_quaternion = _quaternion_from_rpy(*self.gimbal_to_camera_rpy)
        gimbal_to_camera_quaternion = _compose_transform(
            self.gimbal_to_camera_xyz,
            camera_mount_quaternion,
            np.zeros(3, dtype=float),
            optical_quaternion,
        )[1]
        self.camera_to_gimbal_translation, self.camera_to_gimbal_quaternion = _invert_transform(
            self.gimbal_to_camera_xyz,
            gimbal_to_camera_quaternion,
        )

        self.image_pub = None
        self.camera_info_pub = None
        self.serial_pub = None
        self.tf_pub = None
        self.tf_broadcaster = None

        self.last_image_raw_time: Optional[Time] = None
        self.last_serial_time: Optional[Time] = None
        self.latest_gimbal_transform: Optional[TransformStamped] = None
        self.latest_gimbal_transform_time: Optional[Time] = None
        self.latest_camera_derived_transform: Optional[TransformStamped] = None
        self.latest_camera_derived_transform_time: Optional[Time] = None
        self.warned_self_frame_pairs = set()

        self.message_timeout = Duration(seconds=0.5)
        self.serial_timer = self.create_timer(0.05, self._serial_timer_callback)

        self._create_topic_subscriptions()
        self.get_logger().info(
            'ExternalInputBridge started: relaying external inputs to image_raw/camera_info/serial/receive and /tf'
        )

    def _create_topic_subscriptions(self) -> None:
        if self.external_image_topic:
            self.create_subscription(Image, self.external_image_topic, self._image_callback, self.sensor_qos)
        if self.external_compressed_image_topic:
            self.create_subscription(
                CompressedImage,
                self.external_compressed_image_topic,
                self._compressed_image_callback,
                self.sensor_qos,
            )
        if self.external_camera_info_topic:
            self.create_subscription(
                CameraInfo,
                self.external_camera_info_topic,
                self._camera_info_callback,
                self.sensor_qos,
            )
        if self.external_serial_topic:
            self.create_subscription(
                SerialReceiveData,
                self.external_serial_topic,
                self._serial_callback,
                self.sensor_qos,
            )
        if self.external_tf_topic:
            self.create_subscription(TFMessage, self.external_tf_topic, self._tf_callback, self.tf_qos)
        if self.external_gimbal_pose_topic:
            self.create_subscription(
                PoseStamped,
                self.external_gimbal_pose_topic,
                self._gimbal_pose_callback,
                self.sensor_qos,
            )
        if self.external_camera_pose_topic:
            self.create_subscription(
                PoseStamped,
                self.external_camera_pose_topic,
                self._camera_pose_callback,
                self.sensor_qos,
            )
        if self.external_odom_pose_topic:
            self.create_subscription(
                PoseStamped,
                self.external_odom_pose_topic,
                self._odom_pose_callback,
                self.sensor_qos,
            )

    def _get_image_publisher(self):
        if self.image_pub is None:
            self.image_pub = self.create_publisher(Image, 'image_raw', self.sensor_qos)
        return self.image_pub

    def _get_camera_info_publisher(self):
        if self.camera_info_pub is None:
            self.camera_info_pub = self.create_publisher(CameraInfo, 'camera_info', self.sensor_qos)
        return self.camera_info_pub

    def _get_serial_publisher(self):
        if self.serial_pub is None:
            self.serial_pub = self.create_publisher(
                SerialReceiveData,
                'serial/receive',
                self.sensor_qos,
            )
        return self.serial_pub

    def _get_tf_publisher(self):
        if self.tf_pub is None:
            self.tf_pub = self.create_publisher(TFMessage, self.output_tf_topic, self.tf_qos)
        return self.tf_pub

    def _get_tf_broadcaster(self):
        if self.tf_broadcaster is None:
            self.tf_broadcaster = TransformBroadcaster(self)
        return self.tf_broadcaster

    def _parse_vector_parameter(self, name: str) -> np.ndarray:
        raw_value = str(self.declare_parameter(name, '').value).strip()
        cleaned = raw_value.replace('"', '').replace("'", '').replace(',', ' ').strip()
        if not cleaned:
            return np.zeros(3, dtype=float)
        parts = cleaned.split()
        if len(parts) != 3:
            raise ValueError(f'Parameter {name} must contain exactly 3 numbers, got: {raw_value}')
        return np.array([float(part) for part in parts], dtype=float)

    def _message_time(self, stamp) -> Time:
        if stamp.sec == 0 and stamp.nanosec == 0:
            return self.get_clock().now()
        return Time.from_msg(stamp)

    def _has_recent_message(self, last_time: Optional[Time]) -> bool:
        if last_time is None:
            return False
        return (self.get_clock().now() - last_time) <= self.message_timeout

    def _is_same_topic(self, external_topic: str, output_topic: str) -> bool:
        if not external_topic:
            return False
        return self.resolve_topic_name(external_topic) == output_topic

    def _image_callback(self, msg: Image) -> None:
        self.last_image_raw_time = self._message_time(msg.header.stamp)
        if self._is_same_topic(self.external_image_topic, self.output_image_topic):
            return

        image_msg = copy.deepcopy(msg)
        if image_msg.header.frame_id != self.output_camera_frame:
            image_msg.header.frame_id = self.output_camera_frame
        self._get_image_publisher().publish(image_msg)

    def _compressed_image_callback(self, msg: CompressedImage) -> None:
        if self._has_recent_message(self.last_image_raw_time):
            return

        try:
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().error(f'Failed to decode compressed image: {exc}')
            return

        image_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
        image_msg.header = msg.header
        image_msg.header.frame_id = self.output_camera_frame
        self._get_image_publisher().publish(image_msg)

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        if self._is_same_topic(self.external_camera_info_topic, self.output_camera_info_topic):
            return

        camera_info_msg = copy.deepcopy(msg)
        if camera_info_msg.header.frame_id != self.output_camera_frame:
            camera_info_msg.header.frame_id = self.output_camera_frame
        self._get_camera_info_publisher().publish(camera_info_msg)

    def _serial_callback(self, msg: SerialReceiveData) -> None:
        self.last_serial_time = self._message_time(msg.header.stamp)
        if self._is_same_topic(self.external_serial_topic, self.output_serial_topic):
            return

        serial_msg = copy.deepcopy(msg)
        if not serial_msg.header.frame_id:
            serial_msg.header.frame_id = self.output_odom_frame
        self._get_serial_publisher().publish(serial_msg)

    def _tf_callback(self, msg: TFMessage) -> None:
        if self._is_same_topic(self.external_tf_topic, self.output_tf_topic):
            return
        self._get_tf_publisher().publish(copy.deepcopy(msg))

    def _odom_pose_callback(self, msg: PoseStamped) -> None:
        parent_frame = msg.header.frame_id
        if not parent_frame or parent_frame == self.output_odom_frame:
            return
        transform = self._pose_to_transform(msg, parent_frame, self.output_odom_frame)
        self._send_transform(transform)

    def _gimbal_pose_callback(self, msg: PoseStamped) -> None:
        parent_frame = self._resolve_parent_frame(msg, self.output_gimbal_frame, self.output_odom_frame)
        transform = self._pose_to_transform(msg, parent_frame, self.output_gimbal_frame)
        self.latest_gimbal_transform = transform
        self.latest_gimbal_transform_time = self._message_time(transform.header.stamp)
        self._send_transform(transform)

    def _camera_pose_callback(self, msg: PoseStamped) -> None:
        parent_frame = self._resolve_parent_frame(msg, self.output_camera_frame, self.output_odom_frame)
        camera_transform = self._pose_to_transform(msg, parent_frame, self.output_camera_frame)
        translation = np.array([
            camera_transform.transform.translation.x,
            camera_transform.transform.translation.y,
            camera_transform.transform.translation.z,
        ], dtype=float)
        quaternion = np.array([
            camera_transform.transform.rotation.x,
            camera_transform.transform.rotation.y,
            camera_transform.transform.rotation.z,
            camera_transform.transform.rotation.w,
        ], dtype=float)
        gimbal_translation, gimbal_quaternion = _compose_transform(
            translation,
            quaternion,
            self.camera_to_gimbal_translation,
            self.camera_to_gimbal_quaternion,
        )
        transform = TransformStamped()
        transform.header = camera_transform.header
        transform.child_frame_id = self.output_gimbal_frame
        transform.transform.translation.x = float(gimbal_translation[0])
        transform.transform.translation.y = float(gimbal_translation[1])
        transform.transform.translation.z = float(gimbal_translation[2])
        transform.transform.rotation.x = float(gimbal_quaternion[0])
        transform.transform.rotation.y = float(gimbal_quaternion[1])
        transform.transform.rotation.z = float(gimbal_quaternion[2])
        transform.transform.rotation.w = float(gimbal_quaternion[3])

        self.latest_camera_derived_transform = transform
        self.latest_camera_derived_transform_time = self._message_time(transform.header.stamp)
        if not self._has_recent_message(self.latest_gimbal_transform_time):
            self._send_transform(transform)

    def _pose_to_transform(
        self,
        msg: PoseStamped,
        parent_frame: str,
        child_frame: str,
    ) -> TransformStamped:
        transform = TransformStamped()
        transform.header = msg.header
        transform.header.frame_id = parent_frame
        transform.child_frame_id = child_frame
        transform.transform.translation.x = msg.pose.position.x
        transform.transform.translation.y = msg.pose.position.y
        transform.transform.translation.z = msg.pose.position.z
        transform.transform.rotation = msg.pose.orientation
        return transform

    def _resolve_parent_frame(
        self,
        msg: PoseStamped,
        child_frame: str,
        default_parent: str,
    ) -> str:
        parent_frame = (msg.header.frame_id or default_parent).strip()
        if parent_frame == child_frame:
            warning_key = f'{parent_frame}->{child_frame}'
            if warning_key not in self.warned_self_frame_pairs:
                self.warned_self_frame_pairs.add(warning_key)
                self.get_logger().warning(
                    f'Received pose for {child_frame} with header.frame_id={parent_frame}; '
                    f'assuming parent frame {default_parent} instead.'
                )
            return default_parent
        return parent_frame

    def _send_transform(self, transform: TransformStamped) -> None:
        if transform.header.frame_id == transform.child_frame_id:
            warning_key = f'{transform.header.frame_id}->{transform.child_frame_id}'
            if warning_key not in self.warned_self_frame_pairs:
                self.warned_self_frame_pairs.add(warning_key)
                self.get_logger().warning(
                    f'Skipping self transform {transform.header.frame_id} -> {transform.child_frame_id}'
                )
            return
        self._get_tf_broadcaster().sendTransform(transform)

    def _current_pose_transform(self) -> Optional[TransformStamped]:
        if self._has_recent_message(self.latest_gimbal_transform_time):
            return self.latest_gimbal_transform
        if self._has_recent_message(self.latest_camera_derived_transform_time):
            return self.latest_camera_derived_transform
        return None

    def _serial_timer_callback(self) -> None:
        if self._has_recent_message(self.last_serial_time):
            return

        transform = self._current_pose_transform()
        if transform is None:
            return

        transform_msg = copy.deepcopy(transform)
        transform_msg.header.stamp = self.get_clock().now().to_msg()
        self._send_transform(transform_msg)

        quaternion = np.array([
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ], dtype=float)
        roll, pitch, yaw = _euler_from_quaternion(quaternion)

        serial_msg = SerialReceiveData()
        serial_msg.header.stamp = transform_msg.header.stamp
        serial_msg.header.frame_id = self.output_odom_frame
        serial_msg.mode = 0
        serial_msg.bullet_speed = self.external_default_bullet_speed
        serial_msg.roll = float(roll)
        serial_msg.pitch = float(-pitch)
        serial_msg.yaw = float(yaw)
        self._get_serial_publisher().publish(serial_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExternalInputBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
