"""Capture local runtime diagnostics and shut Nav2 down before ending the launch."""
import csv
import re

from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.srv import ManageLifecycleNodes

FIELDS = ("node", "sim_ns", "state", "callback", "window_s", "cpu_pct", "peak_rss_kib",
          "calls", "total_us", "max_us", "input_age_ms")


class RuntimeLog:
    def __init__(self, node):
        self.windows = []
        node.create_subscription(DiagnosticArray, "localization/runtime", self.receive, 20)

    def receive(self, message):
        for status in message.status:
            stamp = message.header.stamp
            values = {kv.key: kv.value for kv in status.values}
            row = {field: values.get(field, "") for field in FIELDS}
            row.update(node=status.name.split("/")[-1], sim_ns=stamp.sec * 10**9 + stamp.nanosec,
                       state=status.message)
            self.windows.append(row)

    def save(self, path):
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
            writer.writeheader()
            writer.writerows(self.windows)


def shutdown_nav2(node, executor, teardown):
    """Bound the lifecycle request. ExitStack still reaps the process group on failure."""
    client = node.create_client(ManageLifecycleNodes, "lifecycle_manager_nav2/manage_nodes")
    try:
        if not client.wait_for_service(timeout_sec=1.0):
            teardown["lifecycle"] = "unavailable"
            return
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=8.0)
        if not future.done():
            client.remove_pending_request(future)
            teardown["lifecycle"] = "timeout"
        else:
            teardown["lifecycle"] = "acknowledged" if future.result().success else "rejected"
    except RuntimeError as error:
        teardown["lifecycle"] = "error"
        teardown["error"] = str(error)
    finally:
        node.destroy_client(client)


def collision_exit(log):
    """Keep missing evidence distinct from a clean process exit."""
    if not log.is_file():
        return "unknown"
    for line in log.read_text(errors="replace").splitlines():
        if not re.search(r"\[collision_monitor-\d+\]:", line):
            continue
        code = re.search(r"exit code (-?\d+)", line)
        if code:
            return int(code[1])
        if "process has finished cleanly" in line:
            return 0
    return "unknown"
