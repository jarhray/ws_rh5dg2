#!/usr/bin/env python3
"""Adversarial scheduling checks on an internally owned PTY, never hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

from test_serial_ros import PseudoHand, RosHarness, NAMESPACE, INITIAL_ANGLES, require
from run_integration import reserve_domain


class DelayedHand(PseudoHand):
    def __init__(self):
        super().__init__(angle_ack=32, stop_ack=2, single_angle_ack=2)
        self.block_address = None
        self.entered = threading.Event()
        self.release = threading.Event()
        self.drop_blocked = False

    def arm(self, address, *, drop=False):
        self.entered.clear()
        self.release.clear()
        self.drop_blocked = drop
        self.block_address = address

    def _reply(self, device_id, command, address, payload):
        if command == 0x11 and address == self.block_address:
            self.block_address = None
            self.entered.set()
            self.release.wait(1.)
            if self.drop_blocked:
                return
        # Finite wire latency makes scheduler fairness observable, even on PTYs.
        time.sleep(.003)
        super()._reply(device_id, command, address, payload)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rh5dg2_interfaces.msg import HandState, TouchState
    from ament_index_python.packages import get_package_prefix
    peer = DelayedHand()
    child = harness = None
    metrics = {}
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    with reserve_domain() as domain, tempfile.TemporaryDirectory(prefix='rh5dg2-scheduler-') as tmp:
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        executable = Path(get_package_prefix('rh5dg2_driver'))/'lib/rh5dg2_driver/hand_node'
        log_path = Path(tmp)/'driver.log'
        peer.start()
        try:
            with log_path.open('w') as log:
                child = subprocess.Popen([str(executable), '--ros-args', '-r', '__ns:='+NAMESPACE,
                    '-p', 'port:='+peer.port, '-p', 'serial_timeout_ms:=250',
                    '-p', 'angle_write_ack:=32', '-p', 'stop_write_ack:=2',
                    '-p', 'single_angle_write_ack:=2',
                    # These checks pause sweeps mid-group, so they need per-register polling.
                    '-p', 'serial_read_mode:=single'],
                    stdout=log, stderr=subprocess.STDOUT,
                    env=dict(os.environ, ROS_LOG_DIR=tmp), start_new_session=True)
            rclpy.init(args=[])
            harness = RosHarness(peer, child)
            harness.wait_fresh()
            require(harness.call('get_state').state.enabled, 'Default startup failed to enable')
            states, touches = [], []
            subscriptions = [
                harness.node.create_subscription(HandState, 'state',
                    lambda msg: states.append((time.monotonic(), msg)), 100),
                harness.node.create_subscription(TouchState, 'touch', touches.append, qos_profile_sensor_data)]
            harness.wait(lambda: bool(states) and bool(touches) and
                         harness.publishers['angle_set'].get_subscription_count() == 1,
                         'ROS observers did not connect')

            def publish(value, age=0.):
                harness.command_id += 1
                msg = harness.command_type()
                msg.command_id = harness.command_id
                ns = harness.node.get_clock().now().nanoseconds-int(age*1e9)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
                msg.values = [value, *INITIAL_ANGLES[1:]]
                harness.publishers['angle_set'].publish(msg)
                return msg.command_id

            # A pending single touch transaction must not block ROS callbacks.
            peer.arm(3001)
            harness.wait(peer.entered.is_set, 'No touch sweep to block')
            before = len(peer.snapshot())
            before_touch = len(touches)
            before_states = len(states)
            started = time.monotonic()
            harness.call('get_state')
            metrics['get_state_during_io_ms'] = (time.monotonic()-started)*1000
            require(metrics['get_state_during_io_ms'] < 80, 'get_state waited for serial')
            for i in range(8):
                latest_id = publish(INITIAL_ANGLES[0]-i-1)
                harness.pause(.008)
            harness.pause(.035)
            require(len(touches) == before_touch, 'Partial touch sweep was published')
            require(len(states)-before_states >= 2, 'State heartbeat blocked behind serial')
            peer.release.set()
            harness.wait(lambda: latest_id in harness.results, 'Latest command was not acknowledged')
            require(harness.results[latest_id].accepted, 'Latest command rejected')
            requests = peer.snapshot()[before:]
            writes = [r for r in requests if r['command'] == 0x12]
            require(len(writes) == 1 and writes[0]['address'] == 1080,
                    'Superseded targets were replayed')
            require(int.from_bytes(writes[0]['frame'][7:9], 'little', signed=True) == INITIAL_ANGLES[0]-8,
                    'Executed target was not the latest')
            index = next(i for i,r in enumerate(requests) if r['command'] == 0x12)
            require(not any(r['address'] == 3033 for r in requests[:index]),
                    'Angle command waited for whole touch sweep')
            require([r['address'] for r in requests[index+1:index+14]] == list(range(1080,1093)),
                    'Nonstandard ACK readback was not completed atomically')
            harness.wait(lambda: len(touches)>before_touch, 'Touch never completed after preemption')
            metrics['coalesced_burst_sent'] = 8
            metrics['coalesced_burst_executed'] = len(writes)
            print('PASS responsive state/services, latest-only angles, preemptible touch, atomic ACK readback', flush=True)

            # Sustained producers cannot starve feedback sweeps indefinitely.
            previous = harness.call('get_state').state
            started = time.monotonic()
            while time.monotonic()-started < 2.5:
                publish(INITIAL_ANGLES[0]-10)
                harness.pause(.008)
            current = harness.call('get_state').state
            require(current.enabled and not current.stale, 'Command stream starved required feedback')
            for field in ('angle_stamp','force_stamp','current_stamp','error_stamp','temperature_stamp','motor_status_stamp'):
                require(getattr(current,field) != getattr(previous,field), 'Starved '+field)
            gaps = [b[0]-a[0] for a,b in zip(states,states[1:])]
            metrics['state_max_gap_ms'] = max(gaps)*1000
            require(max(gaps)<.12, 'State timer suffered serial head-of-line blocking')
            print('PASS feedback progresses under sustained latest-target traffic', flush=True)

            # Clearing errors while a sweep is paused must discard pre-clear words.
            error_samples = []
            subscriptions.append(harness.node.create_subscription(
                harness.feedback_type, 'error_code', error_samples.append, harness.feedback_qos))
            peer.arm(1180)
            with peer.lock:
                peer.registers[1178] = 1
            harness.wait(peer.entered.is_set, 'No error sweep to pause')
            error_samples.clear()
            clear = harness.clients['clear_errors'].call_async(harness.types['clear_errors'].Request())
            harness.pause(.02)
            peer.release.set()
            harness.wait(clear.done, 'Clear-errors response stuck')
            require(clear.result().success, 'Clear-errors command failed')
            harness.wait(lambda: any(s.valid for s in error_samples), 'No post-clear error sample')
            first = next(s for s in error_samples if s.valid)
            require(all(v == 0 for v in first.values), 'Pre-clear words leaked into new error feedback')
            harness.wait_fresh()
            require(harness.call('set_enabled', enabled=True).success, 'Post-clear enable failed')
            print('PASS clear-errors discards any partially acquired pre-clear error sweep', flush=True)

            # Urgent stop cancels old queued writes/enables; no old target replay.
            harness.pause(.05)
            peer.arm(3001)
            harness.wait(peer.entered.is_set, 'No second touch sweep')
            before = len(peer.writes())
            request = harness.types['set_values'].Request(kind=0, values=INITIAL_ANGLES)
            queued = harness.clients['set_values'].call_async(request)
            publish(INITIAL_ANGLES[0]-15)
            harness.pause(.02)
            stop = harness.clients['stop'].call_async(harness.types['stop'].Request())
            harness.pause(.02)
            peer.release.set()
            harness.wait(lambda: stop.done() and queued.done(), 'Deferred service responses stuck')
            require(stop.result().success and not queued.result().success, 'Stop did not cancel older queued write')
            harness.pause(.08)
            writes = peer.writes()[before:]
            require(len(writes)==1 and writes[0]['address']==1301, 'Queued angle executed after stop')
            require(not harness.call('get_state').state.enabled, 'Stop left commands enabled')
            print('PASS urgent stop precedes queued writes and cancels them without replay', flush=True)

            require(harness.call('clear_stop').success, 'Could not clear test stop')
            require(harness.call('set_enabled', enabled=True).success, 'Could not re-enable test driver')
            peer.arm(3001)
            harness.wait(peer.entered.is_set, 'No third touch sweep')
            before = len(peer.writes())
            expired = publish(INITIAL_ANGLES[0]-20, age=.46)
            harness.pause(.08)
            peer.release.set()
            harness.wait(lambda: expired in harness.results, 'Expired command lacks result')
            require(not harness.results[expired].accepted and 'timestamp' in harness.results[expired].message,
                    'Timestamp not rechecked after queue delay')
            require(len(peer.writes())==before, 'Expired command reached serial wire')
            print('PASS command age rechecked at execution after queue delay', flush=True)

            # A failed middle-of-sweep read retains only the last COMPLETE sample.
            peer.arm(1140, drop=True)
            harness.wait(peer.entered.is_set, 'No angle sweep to fail')
            last = harness.call('get_state').state
            peer.release.set()
            harness.wait(lambda: states and not states[-1][1].connected, 'Failed read did not disconnect')
            failed = harness.call('get_state').state
            require(not failed.enabled and not failed.angle_valid and failed.angle_stamp == last.angle_stamp
                    and list(failed.angle_raw)==list(last.angle_raw), 'Partial failed sweep became valid feedback')
            count = len(peer.snapshot())
            harness.pause(.15)
            require(len(peer.snapshot())==count, 'Failed sweep retried/reconnected automatically')
            print('PASS incomplete sweep never published; fault disconnects with no retry', flush=True)
            print('SCHEDULING_METRICS '+json.dumps(metrics, sort_keys=True), flush=True)
            return 0
        except Exception:
            print(log_path.read_text(), flush=True)
            raise
        finally:
            peer.release.set()
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try: child.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=1.)
            if harness is not None: harness.close()
            if rclpy.ok(): rclpy.shutdown()
            peer.close()


if __name__ == '__main__':
    raise SystemExit(main())
