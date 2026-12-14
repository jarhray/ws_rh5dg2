"""Offline ROS transport smoke test: synthetic publishers in a separate context.

No driver, service call, command publisher, or physical serial device is used.
This runs even with UDP blocked when the selected RMW supports in-process
delivery; it does not establish that discovery works across host processes.
"""

import os
import time

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('rh5dg2_interfaces.msg')

from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rh5dg2_interfaces.msg import HandState, TouchState

from rh5dg2_visualization.model import SensorStore
from rh5dg2_visualization.ros_bridge import ROSBridge


def test_two_hand_subscriptions_timestamp_validation_and_read_only_shutdown(monkeypatch, tmp_path):
    # Both contexts read this isolated test domain, never the user's robot graph.
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    for variable in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                     'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
        monkeypatch.delenv(variable, raising=False)
    store = SensorStore()
    viewer_name = f'touch_viewer_test_{os.getpid()}'
    bridge = ROSBridge(store, ('left', 'right'), stale_after=3.0,
                       ros_args=['--ros-args', '-r', f'__node:={viewer_name}'])
    context = Context()
    context.init(args=[])
    source = Node(f'touch_source_test_{os.getpid()}', context=context)
    touch_pubs = {side: source.create_publisher(
        TouchState, f'/inspire/{side}/touch', qos_profile_sensor_data)
        for side in ('left', 'right')}
    state_pubs = {side: source.create_publisher(
        HandState, f'/inspire/{side}/state', 5) for side in ('left', 'right')}

    def publish(side, marker=1.0, stamp_offset=0):
        message = TouchState()
        message.header.stamp = source.get_clock().now().to_msg()
        message.header.stamp.sec += stamp_offset
        message.valid = True
        message.normal_force_n = [marker] * 5
        message.tangential_force_n = [0.2] * 5
        message.direction_deg = [90] * 5
        message.direction_valid = [True] * 5
        message.proximity = [0x123456 if side == 'left' else 0xFEDCBA] * 5
        message.palm_raw = [100, 20, 90, 200, 30, 180, 300, 40, 270]
        touch_pubs[side].publish(message)
        state = HandState()
        state.connected = True
        state.enabled = False
        state.status = f'{side} synthetic test data'
        state_pubs[side].publish(state)

    def until(predicate, action, description):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            assert not bridge.error, bridge.error
            action()
            time.sleep(0.02)
            if predicate():
                return
        raise AssertionError(description + ': ' + (bridge.error or 'timed out'))

    bridge.start()
    try:
        until(lambda: all(store.snapshot(side)[0] and store.snapshot(side)[1]
                          for side in ('left', 'right')),
              lambda: [publish(side) for side in ('left', 'right')],
              'Both sensor-data and reliable state subscriptions must receive')
        for side, proximity in (('left', 0x123456), ('right', 0xFEDCBA)):
            sample, status, history = store.snapshot(side)
            assert sample.valid
            assert sample.proximity == (proximity,) * 5
            assert sample.palm == ((1.0, 0.2, 90.0), (2.0, 0.3, 180.0), (3.0, 0.4, 270.0))
            assert status.connected and not status.enabled
            assert history

        def received_marker(marker):
            sample = store.snapshot('left')[0]
            return sample is not None and sample.normal[0] == marker

        # A just-received message is still invalid if acquisition was too old.
        until(lambda: received_marker(2.0), lambda: publish('left', 2.0, -10),
              'Old acquisition stamp must be received')
        assert not store.snapshot('left')[0].valid
        # Likewise reject a stamp substantially in the future.
        until(lambda: received_marker(3.0), lambda: publish('left', 3.0, 10),
              'Future acquisition stamp must be received')
        assert not store.snapshot('left')[0].valid
        # A new normal sample must recover after the failed samples.
        until(lambda: received_marker(4.0), lambda: publish('left', 4.0),
              'Fresh acquisition must recover')
        assert store.snapshot('left')[0].valid

        publishers = source.get_publisher_names_and_types_by_node(viewer_name, '/')
        assert {name for name, _ in publishers} <= {'/rosout', '/parameter_events'}
        assert not source.get_client_names_and_types_by_node(viewer_name, '/')
        services = source.get_service_names_and_types_by_node(viewer_name, '/')
        assert all(name.startswith(f'/{viewer_name}/') for name, _ in services)
        assert all(kind.startswith('rcl_interfaces/srv/')
                   for _, kinds in services for kind in kinds)
        subscriptions = source.get_subscriber_names_and_types_by_node(viewer_name, '/')
        assert {name for name, _ in subscriptions if name.startswith('/inspire/')} == {
            '/inspire/left/touch', '/inspire/left/state',
            '/inspire/right/touch', '/inspire/right/state'}
    finally:
        bridge.close()
        source.destroy_node()
        context.try_shutdown()
    assert not bridge.error, bridge.error
    assert not bridge._thread.is_alive()
