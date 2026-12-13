"""Keep the DDS context alive until the node has completed its shutdown work."""
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def serve(factory, before_close=None):
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    # These executables own their main thread. Both nodes have periodic timers.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = factory()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.05)
    finally:
        try:
            if before_close and rclpy.ok():
                before_close(node)
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()
