"""Run the headless landmark warehouse and coordinate container shutdown."""
from pathlib import Path
import signal
import subprocess
import sys
from threading import Event

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "benchmarks/recovery"))
from process import stop_process
from runtime import shutdown_nav2


def main():
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("warehouse_supervisor", namespace="aisleops")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    client = node.create_client(Trigger, "lifecycle_manager_nav2/is_active")
    launch = subprocess.Popen([
        "ros2", "launch", "launch/warehouse.launch.py", "namespace:=aisleops", "map:=demo/landmarks.yaml",
        "world:=demo/landmarks.sdf", "recover_localization:=true",
    ], cwd=ROOT, start_new_session=True)
    try:
        ready = False
        while not stop.wait(0.3):
            if launch.poll() is not None:
                raise RuntimeError("warehouse launch exited before a stop request")
            if not ready and client.service_is_ready():
                future = client.call_async(Trigger.Request())
                executor.spin_until_future_complete(future, timeout_sec=1)
                if not future.done():
                    client.remove_pending_request(future)
                elif future.result().success:
                    ready = True
                    print("Nav2 lifecycle active", flush=True)
        status = {}
        shutdown_nav2(node, executor, status)
        print("Nav2 shutdown:", status["lifecycle"], flush=True)
        return 0 if status["lifecycle"] == "acknowledged" else 1
    finally:
        stop_process(launch, launch_owner=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
