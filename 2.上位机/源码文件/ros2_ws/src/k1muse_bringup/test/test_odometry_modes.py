"""Exercise both actual launch branches with Fake STM32 and USB IMU inputs."""

import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
import yaml


def _status_frame(tick, omega=0.3):
    # 32-byte STATUS contract: tick, state/cs/flags/reserved, vx/vy/omega/x/y/yaw.
    yaw = math.pi / 2
    vx, vy = 0.05, 0.1
    payload = struct.pack(
        '<IBBBB6f', tick, 1, 0, 0, 0,
        math.cos(yaw) * vx - math.sin(yaw) * vy,
        math.sin(yaw) * vx + math.cos(yaw) * vy, omega, 3.0, 4.0, yaw)
    body = bytes([0x10, 0x01, 0x80, tick // 50 % 256, len(payload)]) + payload
    crc = 0
    for value in body:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07 if crc & 0x80 else crc << 1) & 0xff
    return b'\xa5\x5a' + body + bytes([crc])


def _imu_frame():
    count = round(0.2 / (2000.0 / 32767.0 * math.pi / 180.0))
    frame = b'\x7e\x23\x17\x04' + struct.pack('<9h', 0, 0, 0, 0, 0, count, 0, 0, 0)
    return frame + bytes([sum(frame) & 0xff])


def _stop_process(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)  # Launch forwards it once to its children.
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


@pytest.mark.parametrize('use_ekf', [False, True])
def test_actual_launch_modes_and_fusion(tmp_path, monkeypatch, use_ekf):
    # Isolate process/endpoint discovery from the previous test's ROS context.
    domain = int(os.environ.get('ROS_DOMAIN_ID', '80')) + 2 + int(use_ekf)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    config_dir = Path(__file__).resolve().parents[1] / 'config'
    # Deliberately conflicting YAML verifies that mode ownership wins.
    odometry_config = yaml.safe_load((config_dir / 'odometry.yaml').read_text())
    odometry_config['chassis_odometry']['ros__parameters'].update({
        'publish_tf': use_ekf, 'odom_frame_id': 'wrong_frame',
    })
    odometry_path = tmp_path / 'odometry.yaml'
    odometry_path.write_text(yaml.safe_dump(odometry_config))
    ekf_config = yaml.safe_load((config_dir / 'ekf.yaml').read_text())
    ekf_config['ekf_filter_node']['ros__parameters'].update({
        'publish_tf': False, 'world_frame': 'map', 'base_link_frame': 'base_footprint',
    })
    ekf_path = tmp_path / 'ekf.yaml'
    ekf_path.write_text(yaml.safe_dump(ekf_config))

    stm_master, stm_slave = os.openpty()
    imu_master, imu_slave = os.openpty()
    command = [
        'ros2', 'launch', 'k1muse_bringup', 'stm32_communication.launch.py',
        f'serial_device:={os.ttyname(stm_slave)}',
        f'use_ekf:={str(use_ekf).lower()}', f'odometry_config:={odometry_path}',
    ]
    if use_ekf:
        command.extend([
            f'imu_device:={os.ttyname(imu_slave)}', f'ekf_config:={ekf_path}',
            'imu_xyz:=0.1 -0.2 0.3', 'imu_rpy:=0 0 1.2',
        ])
    else:
        # These values must remain unevaluated in the raw branch.
        command.extend([
            'imu_device:=/nonexistent_imu', 'imu_config:=/missing/imu.yaml',
            'ekf_config:=/missing/ekf.yaml', 'imu_xyz:=invalid', 'imu_rpy:=invalid',
        ])

    probe = None
    log_path = tmp_path / 'launch.log'
    log = log_path.open('w')
    process = subprocess.Popen(
        command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    tick = 0

    def feed(wheel=True, gyro=False):
        nonlocal tick
        tick += 50
        if wheel:
            os.write(stm_master, _status_frame(tick))
        if gyro:
            os.write(imu_master, _imu_frame())

    def pump(duration, wheel=False, gyro=False):
        deadline = time.monotonic() + duration
        next_frame = time.monotonic()
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()
            if time.monotonic() >= next_frame:
                if wheel or gyro:
                    feed(wheel, gyro)
                next_frame += 0.05
            rclpy.spin_once(probe, timeout_sec=0.01)

    try:
        # Observe the launched robot after its serial node has opened the PTY.
        # Early observers exposed a host discovery/transport issue; keep it
        # in the validation report rather than adding production workarounds.
        deadline = time.monotonic() + 5
        while 'Connected to' not in log_path.read_text():
            assert process.poll() is None, log_path.read_text()
            assert time.monotonic() < deadline, log_path.read_text()
            time.sleep(0.02)
        # Allow the launched C++ nodes to finish initializing before observation.
        # This is a host test startup delay, not a production readiness mechanism.
        time.sleep(1.0)
        assert process.poll() is None, log_path.read_text()
        rclpy.init(args=[], domain_id=domain)
        probe = Node('odometry_modes_probe')
        odom, raw, imu, transforms, mounts = [], [], [], [], []
        probe.create_subscription(Odometry, '/odom', odom.append, qos_profile_sensor_data)
        probe.create_subscription(Odometry, '/odom/raw', raw.append, qos_profile_sensor_data)
        probe.create_subscription(Imu, '/imu/data', imu.append, qos_profile_sensor_data)
        probe.create_subscription(TFMessage, '/tf', transforms.append, 100)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        probe.create_subscription(TFMessage, '/tf_static', mounts.append, static_qos)
        deadline = time.monotonic() + 10
        expected_nodes = {'stm32_communication', 'chassis_odometry'}
        if use_ekf:
            expected_nodes |= {'ybimu_node', 'imu_mount_tf', 'ekf_filter_node'}
        while not expected_nodes.issubset(set(probe.get_node_names())):
            assert time.monotonic() < deadline, (
                probe.context.get_domain_id(), probe.get_node_names(), len(odom),
                log_path.read_text())
            pump(0.05, wheel=True)
        # Graph discovery can precede matching the individual topic endpoints.
        deadline = time.monotonic() + 7
        while not odom:
            assert time.monotonic() < deadline, log_path.read_text()
            pump(0.1, wheel=True)
        pump(0.7, wheel=True)
        expected_owner = 'ekf_filter_node' if use_ekf else 'chassis_odometry'
        assert [info.node_name for info in probe.get_publishers_info_by_topic('/odom')] == [
            expected_owner]
        assert [info.node_name for info in probe.get_publishers_info_by_topic('/tf')] == [
            expected_owner]
        assert odom[-1].header.frame_id == 'odom'
        assert odom[-1].child_frame_id == 'base_link'
        assert transforms
        assert all(
            tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_link'
            for message in transforms for tf in message.transforms)

        if not use_ekf:
            assert not raw and not imu and not mounts
            assert 'ybimu_node' not in probe.get_node_names()
            assert 'ekf_filter_node' not in probe.get_node_names()
            assert odom[-1].pose.pose.position.x == pytest.approx(3.0)
            assert odom[-1].pose.pose.position.y == pytest.approx(4.0)
            assert odom[-1].twist.twist.linear.x == pytest.approx(0.05, abs=1e-6)
            assert odom[-1].twist.twist.linear.y == pytest.approx(0.1, abs=1e-6)
            assert [odom[-1].twist.covariance[i] for i in [0, 7, 35]] == pytest.approx(
                [0.0004, 0.0004, 0.01])
            pump(0.2)  # Drain messages already in transport.
            count = len(odom), len(transforms)
            pump(0.35)
            assert (len(odom), len(transforms)) == count
        else:
            # Existing EKF output with no IMU samples is explicitly only wheel input.
            assert not imu
            wheel_omega = odom[-1].twist.twist.angular.z
            assert wheel_omega == pytest.approx(0.3, abs=0.03)
            pump(2.0, wheel=True, gyro=True)
            assert imu and raw and mounts
            assert raw[-1].header.frame_id == 'wheel_odom'
            assert raw[-1].child_frame_id == 'base_link'
            assert raw[-1].pose.pose.position.x == pytest.approx(3.0)
            assert abs(odom[-1].pose.pose.position.x) < 1.0
            fused_omega = odom[-1].twist.twist.angular.z
            assert abs(fused_omega - 0.2) < abs(wheel_omega - 0.2)
            assert fused_omega == pytest.approx(0.2, abs=0.03)
            assert odom[-1].twist.twist.linear.y == pytest.approx(0.1, abs=0.015)
            mount = [tf for message in mounts for tf in message.transforms
                     if tf.child_frame_id == 'imu_link'][-1]
            assert mount.header.frame_id == 'base_link'
            assert mount.transform.translation.y == pytest.approx(-0.2)
            assert mount.transform.rotation.z == pytest.approx(math.sin(0.6))
            assert imu[-1].orientation_covariance[0] == -1
            assert imu[-1].angular_velocity_covariance[8] == pytest.approx(0.0004)

            # No new IMU frames: wheel measurements continue, with no fake gyro refresh.
            pump(0.2)
            imu_count = len(imu)
            pump(0.8, wheel=True)
            assert len(imu) == imu_count
            assert odom[-1].twist.twist.angular.z > fused_omega + 0.02
            pump(0.2)
            odom_count, raw_count = len(odom), len(raw)
            pump(0.65)
            assert len(raw) == raw_count
            assert len(imu) == imu_count
            assert len(odom) > odom_count  # Upstream prediction after sensor_timeout.

            # A serial read failure exits the driver, while launch/EKF can remain alive.
            os.close(imu_master)
            imu_master = None
            deadline = time.monotonic() + 5
            while 'exit code 1' not in log_path.read_text():
                assert time.monotonic() < deadline, log_path.read_text()
                pump(0.1, wheel=True)
            pump(0.3, wheel=True)
            assert len(imu) == imu_count
    finally:
        _stop_process(process)
        log.close()
        if probe is not None:
            probe.destroy_node()
            rclpy.try_shutdown()
        for fd in [stm_master, stm_slave, imu_master, imu_slave]:
            if fd is not None:
                os.close(fd)


def test_raw_node_default_startup_and_invalid_variance(tmp_path):
    executable = str(Path(get_package_prefix('k1muse_communication')) /
                     'lib/k1muse_communication/chassis_odometry')
    bad = subprocess.run(
        [executable, '--ros-args', '-p', 'twist_variance:=[0.0, 0.1, 0.1]'],
        capture_output=True, text=True, timeout=5)
    assert bad.returncode == 1
    assert 'finite positive values' in bad.stderr

    # Direct startup requires no YAML; configured input/output uses the real C01
    # publisher in the launch test above.
    with (tmp_path / 'node.log').open('w') as log:
        process = subprocess.Popen(
            [executable], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            time.sleep(0.8)
            assert process.poll() is None
        finally:
            _stop_process(process)
        assert process.returncode == 0
