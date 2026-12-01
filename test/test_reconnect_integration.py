#!/usr/bin/env python3
"""Real ROS/coordinator reconnection through a PTY; never open robot hardware.

Run with pytest, or run this file directly. Required environment paths:
YPSPUR_TEST_NODE, YPSPUR_RECONNECT_COORDINATOR, YPSPUR_RECONNECT_LIBRARY.
The test skips when these artifacts or the repository PTY firmware are absent.
Optional: YPSPUR_RECONNECT_FIRMWARE, YPSPUR_RECONNECT_ODOMETRY_NODE,
YPSPUR_RECONNECT_COMMON_YAML. The default omits the downstream odometry node;
set YPSPUR_RECONNECT_ODOMETRY_NODE explicitly to exercise the complete chain.
"""
import ctypes
import errno
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import pytest

# Allow standalone collection to report skipped tests even without a sourced
# ROS build. The autouse fixture below supplies the exact missing path reason.
_REQUIRED_ARTIFACTS_AVAILABLE = all(
    os.environ.get(name) and Path(os.environ[name]).is_file()
    for name in ("YPSPUR_TEST_NODE", "YPSPUR_RECONNECT_COORDINATOR", "YPSPUR_RECONNECT_LIBRARY"))
if _REQUIRED_ARTIFACTS_AVAILABLE:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Imu, JointState
    from std_srvs.srv import Trigger
    from ypspur_ros.msg import ConnectionState
    import yaml

WORKSPACE = Path(__file__).resolve().parents[5]


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def load_firmware():
    path = Path(os.environ.get("YPSPUR_RECONNECT_FIRMWARE", str(
        WORKSPACE / "src/yp-spur/test/coordinator_reconnect.py")))
    if not path.is_file():
        pytest.skip(f"PTY firmware fixture is unavailable: {path}")
    spec = importlib.util.spec_from_file_location("yp_reconnect_firmware", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class RecordedFirmware(module.Firmware):
        def __init__(self, *args, **kwargs):
            self.handshake_binary_offsets = []
            super().__init__(*args, **kwargs)

        def _line(self, line):
            if line.strip() == b"VV":
                self.handshake_binary_offsets.append(len(self.binary_commands))
            super()._line(line)

    return RecordedFirmware


@pytest.fixture(scope="module", autouse=True)
def required_artifacts():
    for name in ("YPSPUR_TEST_NODE", "YPSPUR_RECONNECT_COORDINATOR", "YPSPUR_RECONNECT_LIBRARY"):
        value = os.environ.get(name)
        if not value or not Path(value).is_file():
            pytest.skip(f"set {name} to the built test artifact")
    firmware = Path(os.environ.get("YPSPUR_RECONNECT_FIRMWARE", str(
        WORKSPACE / "src/yp-spur/test/coordinator_reconnect.py")))
    if not firmware.is_file():
        pytest.skip(f"PTY firmware fixture is unavailable: {firmware}")


@pytest.fixture(scope="module")
def observer(tmp_path_factory):
    os.environ["ROS_DOMAIN_ID"] = str(150 + os.getpid() % 50)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain id="any"><General><AllowMulticast>false</AllowMulticast>'
        '</General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
        '<Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')
    os.environ["ROS_LOG_DIR"] = str(tmp_path_factory.mktemp("reconnect_ros_logs"))
    rclpy.init()
    node = rclpy.create_node("ypspur_real_reconnect_test")
    yield node
    node.destroy_node()
    rclpy.shutdown()


class RealStack:
    def __init__(self, observer, directory):
        self.node, self.directory = observer, directory
        self.ns = "/real_reconnect"
        self.Firmware = load_firmware()
        self.firmwares = []
        self.device = directory / "test-serial-pty"
        self.joints, self.states, self.odoms = [], [], []
        self.process = self.odom_process = None
        self.logs = []
        self.subscriptions, self.publishers = [], []
        self.timer = None
        self.known_children = set()
        self.key = 0x62000000 | (os.getpid() & 0xFFFF)
        self.libc = ctypes.CDLL(None, use_errno=True)
        self.ipc_cleanup_allowed = False
        assert self.libc.msgget(self.key, 0) < 0, "test IPC key already exists"
        self.ipc_cleanup_allowed = True
        self.api = ctypes.CDLL(os.environ["YPSPUR_RECONNECT_LIBRARY"])
        self.api.YPSpur_initex_reconnect.argtypes = [ctypes.c_int, ctypes.c_int]
        self.api.YPSpur_initex_reconnect.restype = ctypes.c_int
        self.api.YP_get_vref.argtypes = [ctypes.POINTER(ctypes.c_double),
                                       ctypes.POINTER(ctypes.c_double)]
        self.api.YP_get_vref.restype = ctypes.c_double
        self.api.YPSpur_close_client.argtypes = []
        self.api.YPSpur_close_client.restype = None
        self.coordinator = Path(os.environ["YPSPUR_RECONNECT_COORDINATOR"])
        binary = Path(os.environ["YPSPUR_TEST_NODE"])
        assert binary.is_file() and self.coordinator.is_file()
        firmware = self.Firmware(start_counter=12000)
        self.attach(firmware)
        # This parameter file always names our own PTY link, never a /dev robot path.
        parameters = dict(
            port=str(self.device), ipc_key=self.key, simulate=False, simulate_control=False,
            ypspur_bin=str(self.coordinator), param_file=str(
                WORKSPACE / "src/tsukuba_challenge_2023/yamls/hardware/yp_spur.param"),
            tf_time_offset=0.0, cmd_vel_expire=-1.0, odom_frame_name="odom",
            baselink_frame_name="base_link", ypspur_origin_frame_name="", hz=250.0,
            OdometryMode="diff", avoid_publishing_duplicated_odom=True,
            publish_odom_tf=False, max_joint_id=2, separated_joint_control=False,
            vel=1.67, acc=1.0, angvel=3.14, angacc=1.57)
        for i in range(8):
            parameters.update({f"ad{i}_enable": False, f"ad{i}_name": f"ad{i}",
                               f"ad{i}_gain": 1.0, f"ad{i}_offset": 0.0,
                               f"dio{i}_enable": False, f"dio{i}_name": f"dio{i}",
                               f"dio{i}_output": False, f"dio{i}_input": False,
                               f"dio{i}_default": "HIGH_IMPEDANCE"})
        for i, name in enumerate(("right", "left")):
            parameters.update({f"joint{i}_enable": True, f"joint{i}_name": name,
                               f"joint{i}_accel": 3.14})
        params_file = directory / "ros-parameters.yaml"
        params_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
        sensor_qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions.append(observer.create_subscription(
            JointState, self.ns + "/joint_states", self.joints.append, sensor_qos))
        self.subscriptions.append(observer.create_subscription(
            ConnectionState, self.ns + "/connection_state", self.states.append,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        self.command_pub = observer.create_publisher(Twist, self.ns + "/cmd_vel", 1)
        self.publishers.append(self.command_pub)
        self.status = None
        odom_binary = os.environ.get("YPSPUR_RECONNECT_ODOMETRY_NODE", "")
        if odom_binary:
            assert Path(odom_binary).is_file(), "requested odometry binary is missing"
            self.start_odometry(odom_binary)
        self.process = self.spawn(binary, params_file, directory / "ypspur_ros.log",
                                  ["-r", "connection_state:=" + self.ns + "/connection_state",
                                   "-r", "odom:=" + self.ns + "/unused_driver_odom"])
        self.original_node_pid = self.process.pid

    def spawn(self, binary, params, logfile, extra=()):
        output = logfile.open("w")
        self.logs.append(output)
        env = dict(os.environ, GLOG_logtostderr="1")
        env.pop("LD_PRELOAD", None)  # This test must use the real YP API.
        return subprocess.Popen([str(binary), "--ros-args", "--params-file", str(params),
                                 "-r", "__ns:=" + self.ns, *extra],
                                stdout=output, stderr=subprocess.STDOUT, env=env,
                                start_new_session=True)

    def start_odometry(self, binary):
        parameters = {}
        common = Path(os.environ.get("YPSPUR_RECONNECT_COMMON_YAML", str(
            WORKSPACE / "src/tsukuba_challenge_2023/yamls/common")))
        for name in ("frame_ids.yaml", "common.yaml", "odometry.yaml"):
            parameters.update(yaml.safe_load((common / name).read_text())["/**"]["ros__parameters"])
        parameters.update(input_reliable=False, allow_external_reorder_flush=True,
                          input_history_depth=1000)
        path = self.directory / "odometry-parameters.yaml"
        path.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
        self.subscriptions.append(self.node.create_subscription(
            Odometry, self.ns + "/odom", self.odoms.append, 1000))
        self.status = self.node.create_client(Trigger, self.ns + "/input_status")
        imu_pub = self.node.create_publisher(Imu, self.ns + "/imu", 1000)
        self.publishers.append(imu_pub)

        def publish_imu():
            msg = Imu()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.angular_velocity_covariance[8] = 0.01
            imu_pub.publish(msg)

        self.timer = self.node.create_timer(0.005, publish_imu)
        self.odom_process = self.spawn(binary, path, self.directory / "odometry.log",
                                      ["-r", "/ypspur_ros/connection_state:=" +
                                       self.ns + "/connection_state"])

    def attach(self, firmware):
        replacement = self.directory / "replacement-serial-pty"
        replacement.symlink_to(firmware.path)
        replacement.replace(self.device)
        self.firmwares.append(firmware)

    def detach(self):
        # A closed /dev/pts/N can be reassigned to an unrelated parallel test.
        # Model a disappearing udev link, not a persistent alias to that number.
        self.device.unlink(missing_ok=True)
        self.firmwares[-1].stop()

    def text(self):
        path = self.directory / "ypspur_ros.log"
        return path.read_text(errors="replace") if path.exists() else ""

    def pump(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.assert_alive()
            rclpy.spin_once(self.node, timeout_sec=min(0.01, deadline - time.monotonic()))

    def assert_alive(self):
        if self.process:
            assert self.process.poll() is None, self.text()
        if self.odom_process:
            assert self.odom_process.poll() is None, (self.directory / "odometry.log").read_text()

    def wait(self, condition, timeout=12):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.pump(0.01)
        if not condition():
            odom_log = self.directory / "odometry.log"
            detail = self.text()
            if odom_log.exists():
                detail += "\n--- downstream odometry ---\n" + odom_log.read_text()
            raise AssertionError(detail)

    def coordinator_pid(self):
        matches = re.findall(r"YPSPUR_ROS_CONNECTION event=coordinator_started .*?pid=(\d+)",
                             self.text())
        assert matches, self.text()
        pid = int(matches[-1])
        self.known_children.add(pid)
        return pid

    def connected(self, minimum_generation=1):
        return next((s for s in reversed(self.states)
                     if s.connected and s.generation >= minimum_generation), None)

    def disconnected_after(self, index):
        return any(not s.connected for s in self.states[index:])

    def send_command(self, v, w):
        command = Twist()
        command.linear.x, command.angular.z = v, w
        self.command_pub.publish(command)

    def reference(self):
        assert self.api.YPSpur_initex_reconnect(self.key, 100) >= 0
        v, w = ctypes.c_double(), ctypes.c_double()
        try:
            stamp = self.api.YP_get_vref(ctypes.byref(v), ctypes.byref(w))
            assert stamp > 0 and math.isfinite(v.value) and math.isfinite(w.value)
            return v.value, w.value
        finally:
            self.api.YPSpur_close_client()

    def check_odom_healthy(self):
        if self.status is None:
            return
        future = self.status.call_async(Trigger.Request())
        self.wait(future.done)
        assert future.result().success, future.result().message

    def recovered_samples(self, state):
        return [m for m in self.joints if stamp_ns(m) >= stamp_ns(state)]

    def check_continuity(self, before_joint, before_odom, state):
        self.wait(lambda: len(self.recovered_samples(state)) >= 5)
        after = self.recovered_samples(state)[0]
        assert stamp_ns(after) > stamp_ns(before_joint)
        assert max(abs(a - b) for a, b in zip(after.position, before_joint.position)) < 0.05
        assert all(math.isfinite(value) for m in self.recovered_samples(state)
                   for value in [*m.position, *m.velocity, *m.effort])
        if before_odom:
            self.wait(lambda: any(stamp_ns(m) > stamp_ns(state) for m in self.odoms))
            odom = next(m for m in self.odoms if stamp_ns(m) > stamp_ns(state))
            assert abs(odom.pose.pose.position.x - before_odom.pose.pose.position.x) < 0.02
            assert abs(odom.pose.pose.position.y - before_odom.pose.pose.position.y) < 0.02
            assert odom.pose.covariance[0] >= before_odom.pose.covariance[0]
        self.check_odom_healthy()

    def shutdown(self):
        if self.process and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            self.process.wait(timeout=5)
            assert self.process.returncode == 0, self.text()
        for pid in self.known_children:
            assert not Path(f"/proc/{pid}").exists(), "owned coordinator survived ROS shutdown"

    def close(self):
        if self.timer:
            self.node.destroy_timer(self.timer)
        for process in (self.process, self.odom_process):
            if process and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        # A crashed ROS parent cannot run its child-reaping destructor. Clean
        # only PIDs logged by this test and still naming this exact PTY path.
        for match in re.findall(r"YPSPUR_ROS_CONNECTION event=coordinator_started .*?pid=(\d+)",
                                self.text()):
            pid = int(match)
            try:
                command = Path(f"/proc/{pid}/cmdline").read_bytes()
                if str(self.device).encode() not in command.split(b"\0"):
                    continue
                os.kill(pid, signal.SIGTERM)
                deadline = time.monotonic() + 1.0
                while Path(f"/proc/{pid}/cmdline").exists() and time.monotonic() < deadline:
                    time.sleep(0.01)
                if Path(f"/proc/{pid}/cmdline").exists():
                    os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            except FileNotFoundError:
                pass
        for firmware in self.firmwares:
            firmware.stop()
        for stream in self.logs:
            stream.close()
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        for pub in self.publishers:
            self.node.destroy_publisher(pub)
        if getattr(self, "status", None):
            self.node.destroy_client(self.status)
        if self.ipc_cleanup_allowed:
            queue = self.libc.msgget(self.key, 0)
            if queue >= 0:
                self.libc.msgctl(queue, 0, None)  # Unique queue created only by this test.
        (self.directory / "firmware.json").write_text(json.dumps([
            {"frames": f.frames, "ascii": f.ascii_commands, "binary": f.binary_commands,
             "handshake_binary_offsets": f.handshake_binary_offsets}
            for f in self.firmwares], indent=2))


def test_existing_ipc_key_is_never_removed(monkeypatch, tmp_path):
    class ExistingQueue:
        removed = False

        def msgget(self, key, flags):
            return 42

        def msgctl(self, queue, operation, data):
            self.removed = True
            return 0

    queue = ExistingQueue()
    monkeypatch.setattr(ctypes, "CDLL", lambda *args, **kwargs: queue)
    partial = RealStack.__new__(RealStack)
    with pytest.raises(AssertionError, match="test IPC key already exists"):
        try:
            partial.__init__(None, tmp_path)
        finally:
            partial.close()
    assert not queue.removed


def test_real_node_preserves_unresponsive_unknown_owner_queue(observer, tmp_path):
    # This queue belongs to the fixture. No coordinator is attached, so the
    # real node must time out and retry without assuming ownership or spawning.
    libc = ctypes.CDLL(None, use_errno=True)
    key = 0x63000000 | (os.getpid() & 0xFFFF)
    queue = libc.msgget(key, 0o1000 | 0o2000 | 0o600)  # IPC_CREAT | IPC_EXCL
    assert queue >= 0, f"test IPC key unavailable: errno={ctypes.get_errno()}"
    process = None
    output_path = tmp_path / "unknown-owner-node.log"
    output = None
    try:
        payload = b"externally-owned queue: do not flush"

        class Marker(ctypes.Structure):
            _fields_ = [("message_type", ctypes.c_long),
                        ("payload", ctypes.c_char * len(payload))]

        marker = Marker(17, payload)  # Neither a command nor a client reply route.
        libc.msgsnd.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
        libc.msgrcv.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t,
                               ctypes.c_long, ctypes.c_int]
        libc.msgrcv.restype = ctypes.c_ssize_t
        assert libc.msgsnd(queue, ctypes.byref(marker), len(payload), 0) == 0
        parameters = dict(
            port=str(tmp_path / "must-not-open-a-device"), ipc_key=key,
            simulate=False, simulate_control=False,
            ypspur_bin=os.environ["YPSPUR_RECONNECT_COORDINATOR"], param_file="",
            tf_time_offset=0.0, cmd_vel_expire=0.5, odom_frame_name="odom",
            baselink_frame_name="base_link", ypspur_origin_frame_name="", hz=250.0,
            OdometryMode="diff", avoid_publishing_duplicated_odom=True,
            publish_odom_tf=False, max_joint_id=0, separated_joint_control=False,
            vel=1.67, acc=1.0, angvel=3.14, angacc=1.57)
        for i in range(8):
            parameters.update({f"ad{i}_enable": False, f"ad{i}_name": f"ad{i}",
                               f"ad{i}_gain": 1.0, f"ad{i}_offset": 0.0,
                               f"dio{i}_enable": False, f"dio{i}_name": f"dio{i}",
                               f"dio{i}_output": False, f"dio{i}_input": False,
                               f"dio{i}_default": "HIGH_IMPEDANCE"})
        params = tmp_path / "unknown-owner-parameters.yaml"
        params.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
        env = dict(os.environ, GLOG_logtostderr="1")
        env.pop("LD_PRELOAD", None)
        output = output_path.open("w")
        command = [os.environ["YPSPUR_TEST_NODE"], "--ros-args", "--params-file", str(params),
                   "-r", "__ns:=/unknown_owner_wait"]
        process = subprocess.Popen(
            command, env=env, stdout=output,
            stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic() + 5.0
        while "reason=initializing" not in output_path.read_text(errors="replace"):
            assert process.poll() is None, output_path.read_text(errors="replace")
            assert time.monotonic() < deadline, output_path.read_text(errors="replace")
            time.sleep(0.01)
        # Allow at least three 500 ms retry opportunities. The queued query
        # count below proves the node actually retried, rather than just slept.
        deadline = time.monotonic() + 1.8
        while time.monotonic() < deadline:
            assert process.poll() is None, output_path.read_text(errors="replace")
            assert libc.msgget(key, 0) == queue, "node deleted or replaced the unknown queue"
            time.sleep(0.02)
        log = output_path.read_text(errors="replace")
        assert "event=coordinator_started" not in log, log
        assert "event=waiting reason=ipc_unresponsive" in log, log
        assert "event=recovered" not in log, log
        process.send_signal(signal.SIGINT)
        assert process.wait(timeout=3) == 0, output_path.read_text(errors="replace")
        assert libc.msgget(key, 0) == queue, "node removed the fixture's queue on shutdown"
        received_marker = Marker()
        assert libc.msgrcv(queue, ctypes.byref(received_marker), len(payload), 17, 0o4000) == len(payload)
        assert received_marker.payload == payload, "node flushed or changed the external payload"

        buffer = ctypes.create_string_buffer(2048)
        requests = 0
        while libc.msgrcv(queue, buffer, len(buffer) - ctypes.sizeof(ctypes.c_long),
                          0, 0o4000 | 0o10000) >= 0:  # IPC_NOWAIT | MSG_NOERROR
            requests += 1
        assert ctypes.get_errno() == errno.ENOMSG
        assert requests >= 3, f"only {requests} real IPC retry requests"
        (tmp_path / "unknown-owner-summary.json").write_text(json.dumps(
            {"queue_id": queue, "retry_requests": requests,
             "queue_preserved_after_shutdown": True, "external_payload_preserved": True,
             "coordinator_spawned": False, "node_command": command,
             "coordinator_binary": parameters["ypspur_bin"],
             "device_path": parameters["port"]}, indent=2))
    finally:
        if process is not None:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
            # Any mistakenly spawned child can only belong to this session;
            # clean it without touching another test or an external server.
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        if output is not None:
            output.close()
        libc.msgctl(queue, 0, None)  # The fixture alone owns this queue.


@pytest.fixture
def stack(observer, tmp_path):
    # Retain a handle even if initialization fails after opening a PTY/child.
    stack = RealStack.__new__(RealStack)
    try:
        stack.__init__(observer, tmp_path)
        stack.wait(lambda: stack.connected() and len(stack.joints) > 10 and
                   stack.command_pub.get_subscription_count() > 0)
        if stack.odom_process:
            stack.wait(lambda: len(stack.odoms) > 5 and stack.status.service_is_ready())
        yield stack
    finally:
        if hasattr(stack, "libc"):
            stack.close()


def assert_zero_wire_references(firmware, begin=0):
    # PARAM_w_ref=0 and PARAM_w_ref_highprec=1 are the actual motor reference
    # writes. Check the whole recovery interval, including before ROS receives
    # the connected notification, so a brief stale replay cannot hide behind
    # a later stop command or behind cmd_vel expiry (disabled in this test).
    references = [entry for entry in firmware.binary_commands[begin:] if entry[0] in (0, 1)]
    assert references, "no motor references reached the PTY during recovery"
    assert all(value == 0 for _, _, value in references), references


def test_real_usb_replug_process_restart_and_shutdown(stack):
    initial_pid = stack.coordinator_pid()
    first_state = stack.connected()
    assert first_state.generation == 1
    stack.send_command(0.25, 0.1)
    stack.wait(lambda: stack.reference()[0] > 0.1)
    stack.pump(0.1)
    assert any(param in (0, 1) and value != 0
               for param, _, value in stack.firmwares[-1].binary_commands)

    # Physical USB loss: real read() error, close, wait, open/parameter handshake.
    state_index = len(stack.states)
    stack.detach()
    stack.wait(lambda: stack.disconnected_after(state_index))
    assert [s.generation for s in stack.states[state_index:] if not s.connected] == [1]
    stack.pump(0.2)
    before_joint = stack.joints[-1]
    before_odom = stack.odoms[-1] if stack.odoms else None
    count = len(stack.joints)
    stack.send_command(0.8, -0.4)  # Must be discarded during the outage.
    stack.pump(8.0)
    assert len(stack.joints) == count, "stale joints were published during USB loss"
    assert stack.coordinator_pid() == initial_pid, "USB replug must retain the coordinator PID"
    if before_odom:
        assert stamp_ns(stack.odoms[-1]) == stamp_ns(before_odom)
    replacement = stack.Firmware(start_counter=0)
    stack.attach(replacement)
    stack.wait(lambda: stack.connected(first_state.generation + 1))
    second_state = stack.connected(first_state.generation + 1)
    assert second_state.generation == 2
    stack.check_continuity(before_joint, before_odom, second_state)
    assert stack.process.pid == stack.original_node_pid
    assert stack.coordinator_pid() == initial_pid
    stack.pump(0.2)
    assert stack.reference() == pytest.approx((0.0, 0.0), abs=1e-8)
    assert_zero_wire_references(replacement)

    # Kill only the node-owned coordinator. The real node must reap/restart it
    # while carrying published encoder positions across the new process origin.
    stack.send_command(0.3, -0.1)
    stack.wait(lambda: stack.reference()[0] > 0.1)
    stack.pump(0.15)  # Let normal ROS queries be the last queue sender/receiver.
    state_index = len(stack.states)
    before_joint = stack.joints[-1]
    before_odom = stack.odoms[-1] if stack.odoms else None
    old_handshakes = len(replacement.handshake_binary_offsets)
    os.kill(initial_pid, signal.SIGKILL)
    stack.wait(lambda: stack.disconnected_after(state_index))
    stack.wait(lambda: stack.connected(second_state.generation + 1))
    third_state = stack.connected(second_state.generation + 1)
    assert third_state.generation == 3
    assert [s.generation for s in stack.states[state_index:] if not s.connected] == [2]
    new_pid = stack.coordinator_pid()
    assert new_pid != initial_pid
    assert not Path(f"/proc/{initial_pid}").exists()
    assert stack.process.pid == stack.original_node_pid
    stack.check_continuity(before_joint, before_odom, third_state)
    stack.pump(0.2)
    assert stack.reference() == pytest.approx((0.0, 0.0), abs=1e-8)
    assert len(replacement.handshake_binary_offsets) > old_handshakes
    assert_zero_wire_references(replacement, replacement.handshake_binary_offsets[old_handshakes])

    # Explicit shutdown while the new coordinator is waiting for the missing USB.
    state_index = len(stack.states)
    stack.detach()
    stack.wait(lambda: stack.disconnected_after(state_index))
    assert [s.generation for s in stack.states[state_index:] if not s.connected] == [3]
    stack.shutdown()
    assert "event=stopping" in stack.text()
    recovered = [s.generation for s in stack.states if s.connected]
    assert recovered == [1, 2, 3]
    # Every process generation must acquire its epoch before publishing its
    # first sample. A merely positive startup stamp (formerly 0.005) is wrong.
    epoch_floor = time.time_ns() - 3600 * 1_000_000_000
    assert all(stamp_ns(s) > epoch_floor for s in stack.states if s.connected)
    assert all(stamp_ns(joint) > epoch_floor for joint in stack.joints)
    if stack.odom_process:
        log = (stack.directory / "odometry.log").read_text()
        assert log.count("event=recovered generation=") >= 2, log

    intervals = [(stamp_ns(b) - stamp_ns(a)) * 1e-9
                 for a, b in zip(stack.joints, stack.joints[1:])]
    assert intervals and min(intervals) > 0, "joint source time did not advance"
    max_position_step = max(abs(y - x)
                            for a, b in zip(stack.joints, stack.joints[1:])
                            for x, y in zip(a.position, b.position))
    assert max_position_step < 0.05, "counter/process reset leaked into joint position"
    (stack.directory / "summary.json").write_text(json.dumps({
        "node_pid": stack.original_node_pid, "coordinator_pids": [initial_pid, new_pid],
        "recovered_generations": recovered, "joint_messages": len(stack.joints),
        "odometry_messages": len(stack.odoms), "minimum_joint_dt_sec": min(intervals),
        "maximum_joint_dt_sec": max(intervals), "maximum_joint_position_step_rad": max_position_step,
        "long_usb_outage_sec": 8.0, "expired_commands_disabled": True,
        "post_recovery_vref_zero": True, "recovery_wire_references_all_zero": True,
    }, indent=2))


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, *sys.argv[1:]]))
