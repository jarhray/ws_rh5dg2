"""Read-only ROS subscriptions with all ROS lifetime work on one worker thread."""

from dataclasses import replace
import math
import threading

from .model import HandStatus, SIDES, TouchSample


class ROSBridge:
    def __init__(self, store, sides, stale_after=3.0, ros_args=None):
        self.store = store
        self.sides = tuple(sides)
        if not self.sides or any(side not in SIDES for side in self.sides):
            raise ValueError('sides must contain left and/or right')
        if not math.isfinite(stale_after) or stale_after <= 0:
            raise ValueError('stale_after must be positive and finite')
        self.stale_after = stale_after
        self.ros_args = [] if ros_args is None else list(ros_args)
        self.error = ''
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        if self._thread is not None:
            raise RuntimeError('ROSBridge.start() may only be called once')
        self._thread = threading.Thread(target=self._run, name='touch-ros', daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            if self._thread.is_alive():
                self.error = 'ROS subscriber did not stop within three seconds'

    def _run(self):
        context = executor = node = None
        try:
            # Lazy imports keep --demo usable without a ROS environment.
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from rh5dg2_interfaces.msg import HandState, TouchState

            context = Context()
            context.init(args=self.ros_args)
            node = Node('rh5dg2_touch_viewer', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)

            def on_touch(message, side):
                sample = TouchSample.from_message(message)
                age = node.get_clock().now().nanoseconds * 1e-9 - sample.stamp
                # Receive age alone would make an already stale cached message
                # look live when a viewer first connects. Permit small clock skew.
                if sample.stamp <= 0 or age > self.stale_after or age < -0.5:
                    sample = replace(sample, valid=False)
                self.store.push_touch(side, sample)

            subscriptions = []
            for side in self.sides:
                subscriptions.append(node.create_subscription(
                    TouchState, f'/inspire/{side}/touch',
                    lambda message, side=side: on_touch(message, side),
                    qos_profile_sensor_data))
                subscriptions.append(node.create_subscription(
                    HandState, f'/inspire/{side}/state',
                    lambda message, side=side: self.store.push_status(
                        side, HandStatus.from_message(message)), 5))
            while not self._stop.is_set() and context.ok():
                executor.spin_once(timeout_sec=0.1)
        except Exception as error:
            if not self._stop.is_set():
                self.error = f'{type(error).__name__}: {error}'
        finally:
            # Destruction happens on the same thread as callbacks and spin_once;
            # closing the GUI never shuts down the driver's ROS context.
            cleanup = []
            if executor is not None:
                cleanup.append(lambda: executor.shutdown(timeout_sec=1.0))
            if node is not None:
                cleanup.append(node.destroy_node)
            if context is not None:
                cleanup.append(context.try_shutdown)
            for action in cleanup:
                try:
                    action()
                except Exception as error:
                    detail = f'ROS cleanup {type(error).__name__}: {error}'
                    self.error = f'{self.error}; {detail}' if self.error else detail
