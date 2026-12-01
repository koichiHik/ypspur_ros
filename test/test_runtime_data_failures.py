"""Run the real ROS node with a test-only YP API; no hardware/IPC is accessed."""
import math
import os
import signal
import subprocess
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from ypspur_ros.msg import ConnectionState
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist, WrenchStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml


@pytest.fixture(scope="module")
def observer(tmp_path_factory):
    # Isolate tests from the robot's ROS graph, even when run on the same host.
    os.environ["ROS_DOMAIN_ID"] = str(150 + os.getpid() % 50)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain id="any"><General><AllowMulticast>false</AllowMulticast>'
        '</General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
        '<Peers><Peer address="127.0.0.1"/></Peers>'
        '</Discovery></Domain></CycloneDDS>')
    os.environ["ROS_LOG_DIR"] = str(tmp_path_factory.mktemp("observer_logs"))
    rclpy.init()
    node = rclpy.create_node("ypspur_runtime_test")
    yield node
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture(scope="module")
def blocked_probe_library(tmp_path_factory):
    """Block only the test API's reconnect probe while DDS keeps receiving."""
    directory = tmp_path_factory.mktemp("blocked_probe_api")
    source = directory / "blocked_probe.cpp"
    library = directory / "libblocked_probe.so"
    source.write_text(r'''
#include <cstdlib>
#include <dlfcn.h>
#include <fstream>
#include <string>
#include <unistd.h>
extern "C" int YPSpur_initex_reconnect(int key, int timeout_ms)
{
  if (const char *path = std::getenv("YPSPUR_TEST_PROBE_GATE_FILE"))
  {
    if (std::ifstream(path).good())
    {
      std::ofstream(std::string(path) + ".entered") << "blocked\n";
      while (std::ifstream(path).good()) usleep(1000);
    }
  }
  using Init = int (*)(int, int);
  return reinterpret_cast<Init>(dlsym(RTLD_NEXT, "YPSpur_initex_reconnect"))(key, timeout_ms);
}
''')
    subprocess.run(["c++", "-std=c++11", "-shared", "-fPIC", str(source),
                    "-ldl", "-o", str(library)], check=True, capture_output=True, text=True)
    return library


class RunningNode:
    def __init__(self, observer, directory, *, simulate=False, initial_mode="normal",
                 probe_library=None):
        self.observer = observer
        self.directory = directory
        self.mode_file = directory / "mode"
        self.command_file = directory / "commands"
        self.joint_command_file = directory / "joint_commands"
        self.probe_gate_file = directory / "probe_gate"
        self.probe_entered_file = directory / "probe_gate.entered"
        self.output_file = directory / "node.log"
        self.set_mode(initial_mode)
        params = {
            "port": "/dev/THIS_TEST_MUST_NOT_OPEN_HARDWARE",
            "ipc_key": 0x60000000 + os.getpid(), "simulate": False, "simulate_control": simulate,
            "ypspur_bin": "/THIS_TEST_MUST_NOT_START_A_COORDINATOR",
            "param_file": "", "tf_time_offset": 0.0, "cmd_vel_expire": 0.15,
            "odom_frame_name": "odom", "baselink_frame_name": "base_link",
            "ypspur_origin_frame_name": "", "hz": 250.0, "OdometryMode": "diff",
            "avoid_publishing_duplicated_odom": True, "publish_odom_tf": True,
            "max_joint_id": 2, "separated_joint_control": False,
            "vel": 1.67, "acc": 1.0, "angvel": 3.14, "angacc": 0.5,
        }
        for i in range(8):
            params.update({f"ad{i}_enable": False, f"ad{i}_name": f"ad{i}",
                           f"ad{i}_gain": 1.0, f"ad{i}_offset": 0.0,
                           f"dio{i}_enable": False, f"dio{i}_name": f"dio{i}",
                           f"dio{i}_output": False, f"dio{i}_input": False,
                           f"dio{i}_default": "HIGH_IMPEDANCE"})
        for i, name in enumerate(("right", "left")):
            params.update({f"joint{i}_enable": True, f"joint{i}_name": name,
                           f"joint{i}_accel": 3.14})
        param_file = directory / "params.yaml"
        param_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
        self.messages = {"odom": [], "wrench": [], "joint_states": [], "diagnostics": []}
        self.transforms = []
        self.connection_states = []
        self.subscriptions = []
        self.subscriptions.append(observer.create_subscription(
            ConnectionState, "/runtime_guard_test/connection_state",
            self.connection_states.append,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        for topic, kind in (("odom", Odometry), ("wrench", WrenchStamped),
                            ("joint_states", JointState), ("diagnostics", DiagnosticArray)):
            self.subscriptions.append(observer.create_subscription(
                kind, "/runtime_guard_test/" + topic,
                lambda message, key=topic: self.messages[key].append(message), 100))
        self.subscriptions.append(observer.create_subscription(
            TFMessage, "/tf", lambda message: self.transforms.extend(message.transforms), 100))
        self.publisher = observer.create_publisher(Twist, "/runtime_guard_test/cmd_vel", 10)
        env = os.environ.copy()
        env["LD_PRELOAD"] = os.environ["YPSPUR_TEST_API_LIBRARY"]
        if probe_library is not None:
            env["LD_PRELOAD"] = str(probe_library) + ":" + env["LD_PRELOAD"]
            env["YPSPUR_TEST_PROBE_GATE_FILE"] = str(self.probe_gate_file)
        env["YPSPUR_TEST_MODE_FILE"] = str(self.mode_file)
        env["YPSPUR_TEST_COMMAND_FILE"] = str(self.command_file)
        env["YPSPUR_TEST_JOINT_COMMAND_FILE"] = str(self.joint_command_file)
        env["ROS_LOG_DIR"] = str(directory / "ros_logs")
        self.output = self.output_file.open("w")
        self.process = subprocess.Popen(
            [os.environ["YPSPUR_TEST_NODE"], "--ros-args", "--params-file", str(param_file),
             "-r", "__ns:=/runtime_guard_test"],
            env=env, stdout=self.output, stderr=subprocess.STDOUT)

    def set_mode(self, mode):
        temporary = self.mode_file.with_suffix(".tmp")
        temporary.write_text(mode)
        temporary.replace(self.mode_file)

    def pump(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.observer, timeout_sec=min(0.02, max(0, end - time.monotonic())))

    def wait_for(self, predicate, timeout=6.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            assert self.process.poll() is None, self.output_file.read_text()
            self.pump(0.02)
        assert predicate(), (str({key: len(value) for key, value in self.messages.items()})
                             + "\n" + self.output_file.read_text())

    def commands(self):
        if not self.command_file.exists():
            return []
        return [tuple(map(float, line.split())) for line in self.command_file.read_text().splitlines()]

    def close(self):
        self.probe_gate_file.unlink(missing_ok=True)
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            pytest.fail("Explicit shutdown did not stop the node")
        finally:
            self.output.close()
            for subscription in self.subscriptions:
                self.observer.destroy_subscription(subscription)
            self.observer.destroy_publisher(self.publisher)


@pytest.fixture
def running(observer, tmp_path):
    node = RunningNode(observer, tmp_path)
    try:
        node.wait_for(lambda: all(node.messages.values()))
        yield node
    finally:
        node.close()


def test_normal_payloads_and_stamps(running):
    node = running
    odom = node.messages["odom"][-1]
    assert odom.pose.pose.position.x == 1.0
    assert odom.pose.pose.position.y == 2.0
    assert odom.pose.pose.orientation.z == pytest.approx(math.sin(0.125))
    assert odom.twist.twist.linear.x == 0.2
    assert odom.twist.twist.angular.z == 0.1
    wrench = node.messages["wrench"][-1]
    assert wrench.wrench.force.x == 3.0
    assert wrench.wrench.torque.z == 4.0
    joint = node.messages["joint_states"][-1]
    assert list(joint.name) == ["right", "left"]
    assert list(joint.position) == pytest.approx([0.3, 0.4])
    assert list(joint.velocity) == pytest.approx([0.5, 0.6])
    assert list(joint.effort) == pytest.approx([0.7, 0.8])
    assert node.transforms
    for key in ("odom", "wrench", "joint_states"):
        stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in node.messages[key]]
        assert all(b > a for a, b in zip(stamps, stamps[1:]))


@pytest.mark.parametrize("mode,blocked,independent", [
    ("pose_zero", "odom", "joint_states"),
    ("pose_error", "odom", "wrench"),
    ("force_zero", "wrench", "joint_states"),
    ("force_error", "wrench", "odom"),
    ("joint_zero", "joint_states", "odom"),
    ("joint_stale", "joint_states", "wrench"),
    ("joint_mismatch", "joint_states", "odom"),
])
def test_failure_skips_only_affected_data_and_recovers(running, mode, blocked, independent):
    node = running
    node.set_mode(mode)
    # Drain in-flight ROS messages and allow an existing 100 ms retry to finish.
    node.pump(0.25)
    before = {key: len(messages) for key, messages in node.messages.items()}
    transforms_before = len(node.transforms)
    node.pump(0.4)
    assert node.process.poll() is None, node.output_file.read_text()
    assert len(node.messages[blocked]) == before[blocked]
    assert len(node.messages[independent]) > before[independent]
    recent_transforms = node.transforms[transforms_before:]
    if blocked == "joint_states":
        assert not any(t.child_frame_id in ("right_out", "left_out") for t in recent_transforms)
    elif blocked == "odom":
        assert not any(t.child_frame_id == "base_link" for t in recent_transforms)
    last_stamp = node.messages[blocked][-1].header.stamp
    node.set_mode("normal")
    node.wait_for(lambda: len(node.messages[blocked]) > before[blocked])
    assert node.messages[blocked][-1].header.stamp != last_stamp
    assert "Skipping" in node.output_file.read_text()


def test_repeated_timeouts_keep_callbacks_diagnostics_and_expiry_alive(running):
    node = running
    node.set_mode("joint_stale")
    node.pump(0.25)
    before = len(node.messages["joint_states"])
    diagnostics_before = len(node.messages["diagnostics"])
    command = Twist()
    command.linear.x = 0.42
    command.angular.z = 0.13
    node.wait_for(lambda: node.publisher.get_subscription_count() > 0)
    node.publisher.publish(command)
    node.wait_for(lambda: (0.42, 0.13) in node.commands(), timeout=1)
    node.wait_for(lambda: node.commands()[-1] == (0.0, 0.0), timeout=1)
    node.pump(1.1)
    assert node.process.poll() is None
    assert len(node.messages["joint_states"]) == before
    assert len(node.messages["diagnostics"]) > diagnostics_before
    assert "within 100 ms" in node.output_file.read_text()
    node.set_mode("normal")
    node.wait_for(lambda: len(node.messages["joint_states"]) > before)



def test_existing_retry_recovers_within_same_cycle(running):
    node = running
    before = len(node.messages["joint_states"])
    node.set_mode("joint_retry")
    node.wait_for(lambda: len(node.messages["joint_states"]) > before + 10)
    assert "Skipping joint update" not in node.output_file.read_text()
    assert list(node.messages["joint_states"][-1].position) == pytest.approx([0.3, 0.4])


def test_failed_joint_read_does_not_drive_trajectory_from_stale_values(running):
    node = running
    publisher = node.observer.create_publisher(
        JointTrajectory, "/runtime_guard_test/joint_trajectory", 10)
    try:
        node.set_mode("joint_stale")
        node.pump(0.3)
        node.wait_for(lambda: publisher.get_subscription_count() > 0)
        trajectory = JointTrajectory()
        trajectory.header.stamp = node.observer.get_clock().now().to_msg()
        trajectory.joint_names = ["right", "left"]
        point = JointTrajectoryPoint()
        point.positions = [1.0, 1.0]
        point.velocities = [0.0, 0.0]
        point.time_from_start.sec = 4
        trajectory.points = [point]
        publisher.publish(trajectory)
        node.pump(0.5)
        assert not node.joint_command_file.exists()
        node.set_mode("normal")
        node.wait_for(lambda: node.joint_command_file.exists())
    finally:
        node.observer.destroy_publisher(publisher)


@pytest.mark.parametrize("mode", ["normal", "joint_stale"])
def test_explicit_shutdown_is_preserved(running, mode):
    running.set_mode(mode)
    running.pump(0.2)
    running.process.send_signal(signal.SIGINT)
    assert running.process.wait(timeout=5) == 0


def test_connection_error_keeps_node_alive_and_recovers(running):
    node = running
    node.set_mode("connection_error")
    node.pump(0.3)
    before = len(node.messages["joint_states"])
    node.pump(0.7)
    assert node.process.poll() is None
    assert len(node.messages["joint_states"]) == before
    node.set_mode("normal")
    node.wait_for(lambda: len(node.messages["joint_states"]) > before)
    assert "event=disconnected" in node.output_file.read_text()
    assert "event=recovered" in node.output_file.read_text()


def test_coordinator_restart_preserves_published_wheel_position(running):
    node = running
    prior = list(node.messages["joint_states"][-1].position)
    node.set_mode("connection_error")
    node.pump(0.5)
    before = len(node.messages["joint_states"])
    node.set_mode("restarted")
    node.wait_for(lambda: len(node.messages["joint_states"]) > before)
    assert list(node.messages["joint_states"][-1].position) == pytest.approx(prior)


def test_simulation_still_publishes(observer, tmp_path):
    node = RunningNode(observer, tmp_path, simulate=True)
    try:
        node.wait_for(lambda: all(node.messages.values()))
        joint = node.messages["joint_states"][-1]
        assert list(joint.position) == [0.0, 0.0]
        assert joint.header.stamp.sec > 0
        assert node.messages["odom"][-1].pose.pose.position.x == 0.0
    finally:
        node.close()


def test_commands_queued_during_outage_are_not_replayed(running):
    node = running
    command = Twist()
    command.linear.x = 0.43
    node.wait_for(lambda: node.publisher.get_subscription_count() > 0)
    node.publisher.publish(command)
    node.wait_for(lambda: (0.43, 0.0) in node.commands())
    node.set_mode("connection_error")
    node.wait_for(lambda: node.connection_states and not node.connection_states[-1].connected)
    command.linear.x = 0.78
    for _ in range(5):
        node.publisher.publish(command)
        node.pump(0.02)
    before = len(node.commands())
    node.set_mode("normal")
    node.wait_for(lambda: node.connection_states[-1].connected)
    node.pump(0.1)
    after = node.commands()[before:]
    assert (0.0, 0.0) in after
    assert (0.78, 0.0) not in node.commands()
    command.linear.x = 0.24
    node.publisher.publish(command)
    node.wait_for(lambda: (0.24, 0.0) in node.commands())


def test_multiple_trajectories_queued_during_probe_are_discarded(
        observer, tmp_path, blocked_probe_library):
    node = RunningNode(observer, tmp_path, probe_library=blocked_probe_library)
    publisher = observer.create_publisher(
        JointTrajectory, "/runtime_guard_test/joint_trajectory", 10)
    try:
        node.wait_for(lambda: all(node.messages.values()))
        node.wait_for(lambda: publisher.get_subscription_count() > 0 and
                      node.publisher.get_subscription_count() > 0)
        node.probe_gate_file.touch()
        node.set_mode("connection_error")
        node.wait_for(lambda: node.connection_states and not node.connection_states[-1].connected)
        node.wait_for(node.probe_entered_file.exists)

        # The node is inside the synchronous reconnect probe, so no executor
        # callback can consume these four pending samples (the subscription's
        # KeepLast depth). Its DDS receive threads remain active.
        for index in range(4):
            trajectory = JointTrajectory()
            trajectory.header.stamp = observer.get_clock().now().to_msg()
            trajectory.joint_names = ["right", "left"]
            point = JointTrajectoryPoint()
            point.positions = [1.25 + index * 0.25, 1.5 + index * 0.25]
            point.velocities = [0.0, 0.0]
            point.time_from_start.sec = 8
            trajectory.points = [point]
            publisher.publish(trajectory)
        command = Twist()
        command.linear.x = 0.79
        node.publisher.publish(command)
        node.pump(0.15)
        assert not node.joint_command_file.exists()
        node.set_mode("normal")
        node.probe_gate_file.unlink()
        node.wait_for(lambda: node.connection_states[-1].connected)
        node.pump(0.2)
        assert not node.joint_command_file.exists(), node.joint_command_file.read_text()
        assert (0.79, 0.0) not in node.commands()
        assert "queued motion commands during connection recovery" in node.output_file.read_text()

        # A new trajectory after the boundary still follows the original path.
        trajectory.header.stamp = observer.get_clock().now().to_msg()
        publisher.publish(trajectory)
        node.wait_for(node.joint_command_file.exists)
    finally:
        observer.destroy_publisher(publisher)
        node.close()


def test_initial_connection_failure_waits_then_recovers(observer, tmp_path):
    node = RunningNode(observer, tmp_path, initial_mode="connection_error")
    try:
        node.pump(0.7)
        assert node.process.poll() is None
        assert not node.messages["joint_states"]
        node.set_mode("normal")
        node.wait_for(lambda: bool(node.messages["joint_states"]))
        assert node.connection_states[-1].connected
    finally:
        node.close()


def test_explicit_shutdown_while_waiting_for_initial_connection(observer, tmp_path):
    node = RunningNode(observer, tmp_path, initial_mode="connection_error")
    try:
        node.pump(0.3)
        node.process.send_signal(signal.SIGINT)
        assert node.process.wait(timeout=3) == 0
    finally:
        node.close()


def test_connection_epochs_and_joint_tf_remain_consistent(running):
    node = running
    for mode in ("normal", "restarted", "normal"):
        old_generation = node.connection_states[-1].generation
        node.set_mode("connection_error")
        node.wait_for(lambda: not node.connection_states[-1].connected)
        node.set_mode(mode)
        node.wait_for(lambda: node.connection_states[-1].connected and
                      node.connection_states[-1].generation > old_generation)
        node.pump(0.05)
        joint = node.messages["joint_states"][-1]
        for index, frame in enumerate(("right_out", "left_out")):
            transform = next(t for t in reversed(node.transforms) if t.child_frame_id == frame)
            assert transform.transform.rotation.z == pytest.approx(math.sin(joint.position[index]/2))
            assert transform.transform.rotation.w == pytest.approx(math.cos(joint.position[index]/2))
