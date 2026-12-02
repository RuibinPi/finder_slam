import math
import os
import pty
import random
import select
import signal
import struct
import subprocess
import tempfile
import time
import uuid

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def packet(frame_id, payload, sync=0x55):
    frame = bytes((0x55, sync, frame_id, len(payload))) + payload
    return frame + bytes((sum(frame) & 0xFF,))


def imu_frame(values):
    return packet(0x03, struct.pack("<6h", *values))


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def spin_until(executor, predicate, timeout):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    return predicate()


READ_REPORT_MASK = bytes.fromhex("55 AF 88 01 00 8D")
SET_SIX_AXIS = bytes.fromhex("55 AF 08 01 04 11")


def expect_command(master, expected):
    command = bytearray()
    deadline = time.monotonic() + 5
    while len(command) < len(expected):
        ready, _, _ = select.select([master], [], [], max(0, deadline - time.monotonic()))
        assert ready, f"Timed out waiting for command {expected.hex(' ')}"
        command.extend(os.read(master, len(expected) - len(command)))
    assert command == expected


def imitate_sensor_startup(master, initial_mask):
    expect_command(master, READ_REPORT_MASK)
    os.write(master, packet(0x08, bytes([initial_mask]), sync=0xAF))
    if initial_mask != 0x04:
        expect_command(master, SET_SIX_AXIS)
        expect_command(master, READ_REPORT_MASK)
        reply = packet(0x08, b"\x04", sync=0xAF)
        # The control response may be interleaved with streamed data and split across reads.
        os.write(master, imu_frame((1, 2, 3, 4, 5, 6)) + reply[:3])
        time.sleep(0.02)
        os.write(master, reply[3:])


@pytest.fixture
def driver(monkeypatch, request):
    # Isolate the pseudo-terminal stream from the robot and other ROS nodes.
    domain = random.randrange(35, 90)
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    topic = "/finder_imu_test_" + uuid.uuid4().hex
    context = Context()
    rclpy.init(args=[], context=context)
    receiver = rclpy.create_node("finder_imu_test", context=context)
    messages = []
    subscription = receiver.create_subscription(
        Imu, topic, messages.append, qos_profile_sensor_data
    )
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(receiver)
    master, slave = pty.openpty()

    def disconnect():
        nonlocal master
        if master is not None:
            os.close(master)
            master = None

    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen(
            [
                os.environ["FINDER_IMU_NODE"],
                "--ros-args",
                "-p", f"serial_port:={os.ttyname(slave)}",
                "-p", f"topic_name:={topic}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            initial_mask = getattr(request, "param", 0x04)
            if initial_mask is not None:
                imitate_sensor_startup(master, initial_mask)
                assert spin_until(
                    executor, lambda: subscription.get_publisher_count() == 1, 12
                ), "ROS publisher was not discovered"
                assert not select.select([master], [], [], 0.1)[0], "Unexpected command"
                assert process.poll() is None
            yield executor, messages, master, process, disconnect
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)
            log.seek(0)
            print(log.read())
            disconnect()
            os.close(slave)
            executor.shutdown()
            receiver.destroy_node()
            rclpy.shutdown(context=context)


@pytest.mark.parametrize("driver", [0x3F], indirect=True)
def test_serial_stream(driver):
    executor, messages, master, process, _ = driver
    frame = imu_frame((16384, -32768, 32767, -16384, 100, -100))

    # Cross separate reads in both the header and payload.
    os.write(master, b"\x00\x09\x55")
    assert not spin_until(executor, lambda: bool(messages), 0.12)
    os.write(master, frame[1:9])
    assert not spin_until(executor, lambda: bool(messages), 0.12)
    os.write(master, frame[9:])
    assert spin_until(executor, lambda: len(messages) == 1, 3)

    first = messages[0]
    assert first.header.frame_id == "imu_link"
    assert stamp_ns(first) > 0
    assert first.orientation_covariance[0] == -1.0
    assert list(first.angular_velocity_covariance) == [0.0] * 9
    assert list(first.linear_acceleration_covariance) == [0.0] * 9
    acc_scale = 4.0 * 9.80665 / 32768.0
    gyro_scale = 2000.0 * math.pi / (180.0 * 32768.0)
    assert (
        first.linear_acceleration.x,
        first.linear_acceleration.y,
        first.linear_acceleration.z,
    ) == pytest.approx([16384 * acc_scale, -32768 * acc_scale, 32767 * acc_scale])
    assert (
        first.angular_velocity.x, first.angular_velocity.y, first.angular_velocity.z
    ) == pytest.approx([-16384 * gyro_scale, 100 * gyro_scale, -100 * gyro_scale])

    bad_checksum = bytearray(imu_frame((1, 2, 3, 4, 5, 6)))
    bad_checksum[-1] ^= 1
    bad_length = packet(0x03, b"\x00\x01")
    os.write(master, bad_checksum + bad_length)
    assert not spin_until(executor, lambda: len(messages) > 1, 0.12)

    # A valid foreign frame must be consumed as a whole, even if its payload
    # contains a valid six-axis frame. Two following samples share one write.
    foreign = packet(0x7E, imu_frame((0, 0, 0, 0, 0, 0)))
    reply = packet(0x03, b"\x03", sync=0xAF)
    os.write(
        master,
        foreign + packet(0x06, bytes(8)) + reply
        + imu_frame((1000, 0, 0, 0, 0, 0)) + imu_frame((-2000, 0, 0, 0, 0, 0)),
    )
    assert spin_until(executor, lambda: len(messages) >= 3, 3)
    assert not spin_until(executor, lambda: len(messages) > 3, 0.12)
    assert [message.linear_acceleration.x for message in messages[1:]] == pytest.approx(
        [1000 * acc_scale, -2000 * acc_scale]
    )
    assert stamp_ns(first) < stamp_ns(messages[1]) < stamp_ns(messages[2])
    assert stamp_ns(messages[2]) - stamp_ns(messages[1]) == 5_000_000

    # A corrupted length must not trap a valid frame when the stream goes idle.
    os.write(master, b"\x55\x55\x7e\xff" + imu_frame((3000, 0, 0, 0, 0, 0)))
    assert spin_until(executor, lambda: len(messages) == 4, 3)
    assert messages[3].linear_acceleration.x == pytest.approx(3000 * acc_scale)
    assert stamp_ns(messages[3]) > stamp_ns(messages[2])

    process.send_signal(signal.SIGINT)
    assert process.wait(timeout=3) == 0


def test_serial_disconnect(driver):
    _, _, _, process, disconnect = driver
    disconnect()
    assert process.wait(timeout=3) != 0


@pytest.mark.parametrize("driver", [None], indirect=True)
@pytest.mark.parametrize("ignored_write", [False, True])
def test_unverified_startup_fails(driver, ignored_write):
    executor, messages, master, process, _ = driver
    reply = packet(0x08, b"\x3f", sync=0xAF)
    if ignored_write:
        expect_command(master, READ_REPORT_MASK)
        os.write(master, reply)
        expect_command(master, SET_SIX_AXIS)
    else:
        # A streaming device with a corrupt register reply still fails verification.
        reply = reply[:-1] + bytes([reply[-1] ^ 1])

    for _ in range(3):
        expect_command(master, READ_REPORT_MASK)
        os.write(master, reply + imu_frame((1, 2, 3, 4, 5, 6)))
    assert process.wait(timeout=4) != 0
    assert not spin_until(executor, lambda: bool(messages), 0.1)
