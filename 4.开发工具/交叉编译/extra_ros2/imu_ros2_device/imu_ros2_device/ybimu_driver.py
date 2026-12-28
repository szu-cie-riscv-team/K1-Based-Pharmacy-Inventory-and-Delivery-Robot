"""Publish fresh YB USB gyro measurements without background threads."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import serial
from sensor_msgs.msg import Imu

from .usb_protocol import RawImuParser


class YbImuNode(Node):
    def __init__(self):
        super().__init__('ybimu_node')
        port = self.declare_parameter('port', '/dev/myimu').value
        self._frame_id = self.declare_parameter('frame_id', 'imu_link').value
        self._variance = self._vector_parameter(
            'angular_velocity_variance', [0.0004, 0.0004, 0.0004], positive=True)
        self._bias = self._vector_parameter('gyro_bias', [0.0, 0.0, 0.0])
        if not port or not self._frame_id:
            raise ValueError('port and frame_id must be non-empty')
        self._parser = RawImuParser()
        self._publisher = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self._serial = serial.Serial(port, 115200, timeout=0, exclusive=True)
        self._timer = self.create_timer(0.02, self._poll)
        self.get_logger().info(f'YB USB IMU opened: {port}, 115200 8N1')

    def _vector_parameter(self, name, default, positive=False):
        values = self.declare_parameter(name, default).value
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise ValueError(f'{name} must contain three finite values')
        if positive and any(v <= 0.0 for v in values):
            raise ValueError(f'{name} must contain positive variances')
        return values

    def _poll(self):
        # One bounded nonblocking read per callback; no cached sample is republished.
        gyro = self._parser.feed(self._serial.read(4096))
        if gyro is None:
            return
        stamp = self.get_clock().now().to_msg()
        gyro = tuple(value - bias for value, bias in zip(gyro, self._bias))
        if not all(math.isfinite(v) for v in gyro):
            self.get_logger().error('Ignoring non-finite gyro measurement')
            return
        message = Imu()
        message.header.stamp = stamp
        message.header.frame_id = self._frame_id
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = gyro
        for axis, variance in enumerate(self._variance):
            message.angular_velocity_covariance[axis * 4] = variance
        message.orientation_covariance[0] = -1.0
        message.linear_acceleration_covariance[0] = -1.0
        self._publisher.publish(message)

    def destroy_node(self):
        if hasattr(self, '_serial'):
            self._serial.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YbImuNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, serial.SerialException, OSError) as error:
        rclpy.logging.get_logger('ybimu_node').error(str(error))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
