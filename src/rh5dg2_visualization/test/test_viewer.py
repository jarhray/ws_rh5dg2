"""Offscreen interaction tests; never start a driver or touch a device."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from dataclasses import replace
import math
import time

import pytest
from PyQt5.QtWidgets import QApplication

from rh5dg2_visualization.app import STYLE, TouchWindow, parse_args
from rh5dg2_visualization.mapping import POSITIONS, load_mapping, save_mapping
from rh5dg2_visualization.model import SensorStore, TouchSample


@pytest.fixture(scope='module')
def app():
    application = QApplication.instance() or QApplication([])
    application.setStyleSheet(STYLE)
    return application


@pytest.fixture
def window(app):
    args, _ = parse_args(['--side', 'both', '--demo'])
    result = TouchWindow(args, load_mapping(), SensorStore())
    result.timer.stop()
    result.demo_timer.stop()
    result.show()
    app.processEvents()
    yield result
    result.close()
    app.processEvents()


def test_mirrored_palm_and_group_assignment_survive_save(window, tmp_path):
    left = window.panels['left']
    right = window.panels['right']
    thumb = left.diagram.TIPS[4]
    assert left.diagram.screen_point(thumb).x() < 235
    assert right.diagram.screen_point(thumb).x() > 235
    left.mapping_boxes[0].setCurrentIndex(2)
    assert left.mapping == ['pinky_side', 'center', 'thumb_side']
    assert right.mapping == list(POSITIONS)
    path = tmp_path / 'mapping.json'
    save_mapping(path, window.mapping)
    assert load_mapping(path) == window.mapping
    assert left.mapping_boxes[2].currentIndex() == 0


def test_sensor_selection_baseline_and_pause(window):
    window.select_sensor('right', 4)
    window.set_baseline()
    window.refresh()
    sample = window.store.snapshot('right')[0]
    assert window.prox_plot.finger == 4
    assert window.prox_plot.baseline == sample.proximity[4]
    assert window.panels['right'].fingers.item(4, 4).text().endswith('Δ +0')
    plotted = window.prox_plot.history
    window.pause.setChecked(True)
    window.demo_sample()
    window.refresh()
    assert window.prox_plot.history == plotted
    window.pause.setChecked(False)
    window.refresh()
    assert window.prox_plot.history != plotted
    window.clear_baseline()
    window.refresh()
    assert window.prox_plot.baseline == 0


def test_stale_values_dim_and_baseline_rejected(window):
    sample, _, _ = window.store.snapshot('left')
    window.store.push_touch('left', replace(sample, stamp=sample.stamp + 1,
                                           received_at=time.monotonic() - 10))
    window.refresh()
    assert window.panels['left'].badge.text() == '触觉数据过期'
    assert not window.panels['left'].diagram.live
    window.set_baseline()
    assert window.panels['left'].baseline is None
    assert '无法记录基线' in window.notice.text()
    assert '0.0 Hz' in window.panels['left'].status.text()


def test_invalid_direction_and_force_render_without_arrows(window, app):
    sample = window.store.snapshot('left')[0]
    window.store.push_touch('left', replace(sample, stamp=sample.stamp + 1,
        normal=(math.nan,) * 5, tangential=(math.nan,) * 5,
        direction_valid=(False,) * 5, palm=((math.nan, math.nan, math.nan),) * 3))
    window.refresh()
    app.processEvents()
    assert window.panels['left'].fingers.item(0, 1).text() == '—'
    assert window.panels['left'].fingers.item(0, 3).text() == '—'
    assert window.panels['left'].palms.item(0, 3).text() == '—'
    assert not window.grab().isNull()


def test_waiting_window_and_view_switch(app):
    args, ros_args = parse_args(['--side', 'both', '--ros-args', '-p', 'use_sim_time:=true'])
    assert ros_args == ['--ros-args', '-p', 'use_sim_time:=true']
    w = TouchWindow(args, load_mapping(), SensorStore())
    try:
        w.timer.stop()
        w.view.setCurrentIndex(1)
        w.refresh()
        assert w.panels['left'].isHidden()
        assert not w.panels['right'].isHidden()
        assert w.panels['right'].badge.text() == '等待触觉数据'
        assert w.panels['right'].fingers.item(0, 1).text() == '—'
    finally:
        w.close()


def test_bad_mapping_is_rejected(tmp_path):
    path = tmp_path / 'broken.json'
    path.write_text('{"left": ["center", "center", "center"], "right": []}')
    with pytest.raises(ValueError):
        load_mapping(path)


@pytest.mark.parametrize('value', ['nan', 'inf', '-1', '0'])
def test_bad_timeout_is_rejected(value):
    with pytest.raises(SystemExit):
        parse_args(['--stale-after', value])
