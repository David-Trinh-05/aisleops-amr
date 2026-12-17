"""Check evidence handling independently of the availability of a simulator."""
from concurrent.futures import Future
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from nav2_msgs.srv import ManageLifecycleNodes

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmarks/recovery"))
from runtime import collision_exit, shutdown_nav2


class TeardownTest(unittest.TestCase):
    def test_monitor_exit_is_not_the_launch_exit(self):
        with TemporaryDirectory() as folder:
            log = Path(folder) / "warehouse.log"
            self.assertEqual(collision_exit(log), "unknown")
            log.write_text("[INFO] [controller_server-1]: process has finished cleanly\n")
            self.assertEqual(collision_exit(log), "unknown")
            log.write_text("[ERROR] [collision_monitor-12]: process has died [pid 1, exit code -11, cmd ...]\n")
            self.assertEqual(collision_exit(log), -11)
            log.write_text("[INFO] [collision_monitor-12]: process has finished cleanly [pid 2]\n")
            self.assertEqual(collision_exit(log), 0)

    def test_lifecycle_outcomes_and_bounded_wait(self):
        for expected in ("acknowledged", "rejected", "timeout", "unavailable"):
            with self.subTest(expected=expected):
                node, executor, result = Mock(), Mock(), {}
                client = node.create_client.return_value
                client.wait_for_service.return_value = expected != "unavailable"
                future = Future()
                if expected != "timeout":
                    future.set_result(SimpleNamespace(success=expected == "acknowledged"))
                client.call_async.return_value = future
                shutdown_nav2(node, executor, result)
                self.assertEqual(result["lifecycle"], expected)
                node.destroy_client.assert_called_once_with(client)
                if expected == "unavailable":
                    client.call_async.assert_not_called()
                else:
                    args = client.call_async.call_args.args
                    self.assertEqual(args[0].command, ManageLifecycleNodes.Request.SHUTDOWN)
                    executor.spin_until_future_complete.assert_called_once_with(future, timeout_sec=8.0)
                if expected == "timeout":
                    client.remove_pending_request.assert_called_once_with(future)


if __name__ == "__main__":
    unittest.main()
