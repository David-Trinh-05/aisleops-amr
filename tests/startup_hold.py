"""Exercise pre-goal holds with the actual gate and mission, without Nav2."""
from contextlib import ExitStack
import os
from pathlib import Path
import secrets
import sys
from tempfile import TemporaryDirectory
from time import monotonic
from uuid import uuid4

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "benchmarks/recovery"))
from process import start


def exercise(folder, reason):
    ns = "startup_" + uuid4().hex
    node = rclpy.create_node("startup_test", namespace=ns)
    events, gates, speeds = [], [], []
    durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "mission_status", lambda m: events.append(m.data), durable)
    node.create_subscription(String, "localization/gate_state", lambda m: gates.append(m.data), 10)
    node.create_subscription(TwistStamped, "cmd_vel_guarded", lambda m: speeds.append(m.twist.linear.x), 20)
    reports = node.create_publisher(DiagnosticArray, "localization/scan_agreement", 10)

    def report(health):
        msg = DiagnosticArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.status = [DiagnosticStatus(
            message="matching" if health == "tracking" else "no_recent_scan",
            values=[KeyValue(key="health_state", value=health), KeyValue(key="loss_latched", value="false")],
        )]
        reports.publish(msg)

    def wait(condition, health=None):
        end = monotonic() + 8
        while monotonic() < end:
            if health:
                report(health)
            rclpy.spin_once(node, timeout_sec=0.04)
            if condition():
                return
        raise RuntimeError(f"{reason} timed out, states={gates[-4:]}, events={events}")

    with ExitStack() as stack:
        stack.callback(node.destroy_node)

        def launch(name):
            stack.enter_context(start(
                ["ros2", "run", "aisleops_mission", name, "--ros-args", "-r", f"__ns:=/{ns}",
                 "-p", "recover_localization:=true"], folder / f"{reason}-{name}.log", ROOT,
            ))

        launch("localization_gate")
        wait(lambda: "OPEN" in gates, "tracking")
        wait(lambda: "HOLD " + reason in gates, "unavailable" if reason.endswith("unavailable") else None)
        # The mission starts after the gate latches, as in the archived trials.
        launch("delivery_mission")
        wait(lambda: any(e.startswith("NEEDS_HELP ") for e in events))
        expected = "startup_" + reason
        if events != ["HOLD receive", "NEEDS_HELP receive " + expected]:
            raise RuntimeError(f"Unexpected startup events {events}")
        wait(lambda: "NEEDS_HELP " + expected in gates)
        begin = len(speeds)
        wait(lambda: len(speeds) >= begin + 6, "tracking")
        if any(speeds) or "OPEN" in gates[gates.index("HOLD " + reason):]:
            raise RuntimeError("Startup hold released unexpectedly")
        print("PASS", expected, "remained stopped after tracking resumed")


def main():
    with TemporaryDirectory(prefix="aisleops-startup-") as folder:
        os.environ.update(ROS_DOMAIN_ID=str(170 + secrets.randbelow(40)),
                          ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=folder)
        for key in ("ROS_STATIC_PEERS", "ROS_LOCALHOST_ONLY"):
            os.environ.pop(key, None)
        rclpy.init()
        try:
            for reason in ("localization_stale", "localization_unavailable"):
                exercise(Path(folder), reason)
        finally:
            rclpy.shutdown()


if __name__ == "__main__":
    main()
