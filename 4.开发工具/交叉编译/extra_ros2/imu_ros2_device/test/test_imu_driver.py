"""Verify fresh IMU messages and serial cleanup through a pseudo-terminal."""

import math
import os
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import serial

from imu_ros2_device.ybimu_driver import YbImuNode
from test_usb_protocol import raw_frame


def test_new_samples_covariance_bias_no_cache_and_close():
    master, slave = os.openpty()
    rclpy.init(args=[
        '--ros-args', '-p', f'port:={os.ttyname(slave)}',
        '-p', 'gyro_bias:=[0.01, -0.02, 0.03]',
        '-p', 'angular_velocity_variance:=[0.001, 0.002, 0.003]',
    ])
    driver = YbImuNode()
    probe = Node('imu_test_probe')
    messages = []
    probe.create_subscription(Imu, '/imu/data', messages.append, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(probe)

    def pump(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)

    try:
        deadline = time.monotonic() + 5.0
        while driver._publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            pump(0.05)
        assert driver._publisher.get_subscription_count() == 1
        pump(0.1)
        assert not messages

        frame = raw_frame()
        os.write(master, frame[:10])
        pump(0.06)
        assert not messages
        before = probe.get_clock().now().nanoseconds
        os.write(master, frame[10:])
        pump(0.15)
        assert len(messages) == 1
        first = messages[-1]
        stamp = first.header.stamp.sec * 10**9 + first.header.stamp.nanosec
        assert before <= stamp <= probe.get_clock().now().nanoseconds
        ratio = 2000.0 / 32767.0 * math.pi / 180.0
        assert [first.angular_velocity.x, first.angular_velocity.y,
                first.angular_velocity.z] == pytest.approx(
                    [100 * ratio - 0.01, -200 * ratio + 0.02, 300 * ratio - 0.03])
        assert first.header.frame_id == 'imu_link'
        assert list(first.angular_velocity_covariance) == pytest.approx(
            [0.001, 0, 0, 0, 0.002, 0, 0, 0, 0.003])
        assert first.orientation_covariance[0] == -1
        assert first.linear_acceleration_covariance[0] == -1

        os.write(master, frame)
        pump(0.12)
        assert len(messages) == 2
        assert messages[-1].header.stamp != first.header.stamp
        os.write(master, frame + raw_frame((0, 0, 400)))
        pump(0.12)
        assert len(messages) == 3
        assert messages[-1].angular_velocity.z == pytest.approx(400 * ratio - 0.03)
        bad = bytearray(frame)
        bad[-1] ^= 1
        os.write(master, bad)
        pump(0.2)
        assert len(messages) == 3

        os.close(master)
        master = None
        with pytest.raises((serial.SerialException, OSError)):
            pump(0.1)
    finally:
        executor.shutdown()
        driver.destroy_node()
        assert not driver._serial.is_open
        probe.destroy_node()
        rclpy.try_shutdown()
        if master is not None:
            os.close(master)
        os.close(slave)
