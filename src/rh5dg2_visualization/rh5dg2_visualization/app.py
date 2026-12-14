"""Read-only tactile dashboard. Demo is entirely local and creates no ROS node."""
import argparse
import math
from pathlib import Path
import signal
import sys
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFileDialog, QFrame, QHBoxLayout,
    QHeaderView, QLabel, QMainWindow, QMessageBox, QPushButton, QScrollArea,
    QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from .mapping import POSITIONS, POSITION_LABELS, assign_position, load_mapping, save_mapping
from .model import HandStatus, SensorStore, TouchSample, freshness
from .widgets import (
    AMBER, FINGER_NAMES, MUTED, TEAL, HandDiagram, ProximityLegend, TrendPlot,
    display_direction, number, proximity_color,
)

SIDE_LABELS = {'left': '左手', 'right': '右手', 'both': '双手'}
STATES = {'waiting': '等待触觉数据', 'invalid': '触觉数据无效', 'stale': '触觉数据过期', 'live': '触觉数据正常'}
STYLE = '''
QWidget { background: #0b1520; color: #dce8f1; font-family: "Noto Sans CJK SC"; font-size: 12px; }
QFrame#card { background: #101f2c; border: 1px solid #263d4e; border-radius: 10px; }
QFrame#card QLabel, QFrame#card QWidget { background: transparent; }
QLabel#title { font-size: 24px; font-weight: bold; }
QLabel#subtitle { color: #8d9eaf; }
QLabel#section { font-size: 16px; font-weight: bold; }
QPushButton, QComboBox, QDoubleSpinBox { background: #1c3142; border: 1px solid #375369; border-radius: 5px; padding: 6px 9px; }
QPushButton:hover { border-color: #4de0c0; }
QPushButton:checked { background: #365369; }
QComboBox QAbstractItemView { background: #1c3142; selection-background-color: #375369; }
QTableWidget { background: #101f2c; gridline-color: #253c4b; border: none; }
QHeaderView::section { background: #1a2e3e; color: #8d9eaf; border: none; padding: 6px 2px; }
QScrollArea { border: none; }
QToolTip { background: #253c4b; color: white; border: 1px solid #527086; }
'''


def label(text, name=None):
    widget = QLabel(text)
    if name:
        widget.setObjectName(name)
    return widget


def table(headers, rows):
    result = QTableWidget(rows, len(headers))
    result.setHorizontalHeaderLabels(headers)
    result.verticalHeader().hide()
    result.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    result.setEditTriggers(QTableWidget.NoEditTriggers)
    result.setSelectionMode(QTableWidget.NoSelection)
    result.setFocusPolicy(Qt.NoFocus)
    result.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    result.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    for row in range(rows):
        result.setRowHeight(row, 40)
        for col in range(len(headers)):
            item = QTableWidgetItem('—')
            item.setTextAlignment(Qt.AlignCenter)
            result.setItem(row, col, item)
    result.setFixedHeight(35 + rows * 40)
    return result


class HandPanel(QFrame):
    def __init__(self, side, mapping, select_callback):
        super().__init__()
        self.side, self.mapping = side, mapping
        self.baseline = None
        self.setObjectName('card')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 14)
        heading = QHBoxLayout()
        heading.addWidget(label(SIDE_LABELS[side] + '  /  ' + side.upper(), 'section'))
        heading.addStretch()
        self.badge = label(STATES['waiting'])
        heading.addWidget(self.badge)
        layout.addLayout(heading)
        self.status = label('等待 /inspire/' + side + '/touch', 'subtitle')
        layout.addWidget(self.status)
        self.driver_status = label('驱动状态：等待 /state', 'subtitle')
        layout.addWidget(self.driver_status)
        body = QHBoxLayout()
        self.diagram = HandDiagram(side, mapping)
        self.diagram.selected.connect(lambda index: select_callback(side, index))
        body.addWidget(self.diagram, 4)
        values = QVBoxLayout()
        self.fingers = table(['指尖', '法向 N', '切向 N', '方向 °', '接近 raw'], 5)
        self.fingers.setMinimumWidth(400)
        self.fingers.horizontalHeader().setSectionResizeMode(4, QHeaderView.Fixed)
        self.fingers.setColumnWidth(4, 105)
        self.fingers.cellClicked.connect(lambda row, col: select_callback(side, row))
        values.addWidget(self.fingers)
        self.palms = table(['掌部组', '法向 N', '切向 N', '方向 °'], 3)
        values.addWidget(self.palms)
        values.addStretch()
        body.addLayout(values, 6)
        layout.addLayout(body)
        hint = label('● 中心填色：法向力   ↗ 箭头：切向力   ◯ 外环颜色：接近原始值', 'subtitle')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.proximity_legend = ProximityLegend()
        layout.addWidget(self.proximity_legend)
        layout.addWidget(label('掌部位置暂定 · 下拉修改会交换对应组，保持位置唯一', 'subtitle'))
        mapping_row = QHBoxLayout()
        self.mapping_boxes = []
        for group in range(3):
            mapping_row.addWidget(label(f'掌 {group + 1}'))
            combo = QComboBox()
            combo.addItems(POSITION_LABELS)
            combo.setCurrentIndex(POSITIONS.index(mapping[group]))
            combo.currentIndexChanged.connect(lambda index, group=group: self.assign(group, index))
            self.mapping_boxes.append(combo)
            mapping_row.addWidget(combo, 1)
        layout.addLayout(mapping_row)
        self.cached_display = None

    def assign(self, group, position):
        assign_position(self.mapping, group, POSITIONS[position])
        for combo, assignment in zip(self.mapping_boxes, self.mapping):
            combo.blockSignals(True)
            combo.setCurrentIndex(POSITIONS.index(assignment))
            combo.blockSignals(False)
        self.diagram.update()

    def refresh(self, sample, status, history, now, timeout, force_max, proximity_max):
        state = freshness(sample, now, timeout)
        live = state == 'live'
        self.badge.setText(STATES[state])
        self.badge.setStyleSheet('color: ' + (TEAL if live else AMBER if state != 'waiting' else MUTED))
        age = max(0., now - sample.received_at) if sample else 0.
        recent = [s for s in history if now - s.received_at <= 15.]
        hz = ((len(recent) - 1) / (recent[-1].received_at - recent[0].received_at)
              if len(recent) > 1 and recent[-1].received_at > recent[0].received_at else 0.)
        if not live:
            hz = 0.
        self.status.setText(f'/inspire/{self.side}/touch  ·  {hz:.1f} Hz  ·  ' +
                            (f'最后更新 {age:.1f} s 前' if sample else '尚无采样'))
        if status is None or now - status.received_at > timeout:
            driver_text = '驱动状态：未知 / 未收到新状态'
        else:
            driver_text = ('驱动：' + ('已连接' if status.connected else '已断开') +
                           '  ·  ' + ('命令接收已使能' if status.enabled else '命令接收已禁用') +
                           ('  ·  关键反馈过期' if status.stale else ''))
        self.driver_status.setText(driver_text)
        self.driver_status.setToolTip(status.status if status else '仅订阅状态，不发送控制命令')
        self.diagram.sample = sample
        self.diagram.live = live
        self.diagram.force_max, self.diagram.proximity_max = force_max, proximity_max
        self.proximity_legend.set_maximum(proximity_max)
        self.diagram.update()
        # Values remain visible when stale, but become grey; never replace missing data with zero.
        key = (sample, live, self.baseline, proximity_max)
        if key == self.cached_display:
            return
        self.cached_display = key
        for row in range(5):
            direction = (number(display_direction(sample.direction[row], palm=False), 0)
                         if sample and sample.direction_valid[row] else '—')
            self.fingers.item(row, 3).setToolTip(
                f'原始方向 {sample.direction[row]}°；指尖原始 0° 朝上'
                if sample and sample.direction_valid[row] else '方向无效')
            prox = str(sample.proximity[row]) if sample else '—'
            if sample and self.baseline is not None:
                prox += f'\nΔ {sample.proximity[row] - self.baseline[row]:+d}'
            cells = [FINGER_NAMES[row], number(sample.normal[row]) if sample else '—',
                     number(sample.tangential[row]) if sample else '—', direction, prox]
            for col, text in enumerate(cells):
                item = self.fingers.item(row, col)
                item.setText(text)
                item.setForeground(
                    proximity_color(sample.proximity[row] if sample else 0, proximity_max, live=live)
                    if col == 4 else QColor('#dce8f1' if live else MUTED))
        for row in range(3):
            values = sample.palm[row] if sample else (float('nan'), float('nan'), 65535)
            direction_valid = 0 <= values[2] <= 359 and math.isfinite(values[1])
            self.palms.item(row, 3).setToolTip(
                f'原始方向 {values[2]:g}°；显示已旋转 180°' if direction_valid else '方向无效')
            cells = [f'掌 {row + 1}', number(values[0]), number(values[1]),
                     number(display_direction(values[2], palm=True), 0) if direction_valid else '—']
            for col, text in enumerate(cells):
                item = self.palms.item(row, col)
                item.setText(text)
                item.setForeground(QColor('#dce8f1' if live else MUTED))


class TouchWindow(QMainWindow):
    def __init__(self, args, mapping, store, bridge=None):
        super().__init__()
        self.args, self.mapping, self.store, self.bridge = args, mapping, store, bridge
        self.sides = ('left', 'right') if args.side == 'both' else (args.side,)
        self.started = time.monotonic()
        self.setWindowTitle('RH5DG2 · 触觉与接近觉' + (' · 离线演示' if args.demo else ''))
        self.resize(1500 if len(self.sides) == 2 else 1120, 1030)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        root = QWidget()
        scroll.setWidget(root)
        self.setCentralWidget(scroll)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(12)
        header = QHBoxLayout()
        header.addWidget(label('RH5DG2  /  触觉与接近觉', 'title'))
        header.addStretch()
        header.addWidget(label('离线演示 · 合成数据' if args.demo else 'ROS 2 · 只读监控', 'section'))
        layout.addLayout(header)
        layout.addWidget(label('五指触觉 · 掌部三组 · 接近原始值    /    掌心朝向观察者', 'subtitle'))
        controls = QHBoxLayout()
        controls.addWidget(label('显示'))
        self.view = QComboBox()
        for side in ((self.sides + ('both',)) if len(self.sides) == 2 else self.sides):
            self.view.addItem(SIDE_LABELS[side], side)
        self.view.setCurrentIndex(self.view.count() - 1)
        self.view.currentIndexChanged.connect(self.set_visible_sides)
        controls.addWidget(self.view)
        controls.addWidget(label('力色标上限 N'))
        self.force_scale = QDoubleSpinBox()
        self.force_scale.setRange(.01, 655.34)
        self.force_scale.setValue(10)
        controls.addWidget(self.force_scale)
        controls.addWidget(label('接近色标上限 raw'))
        self.prox_scale = QDoubleSpinBox()
        self.prox_scale.setRange(1, 16777215)
        self.prox_scale.setDecimals(0)
        self.prox_scale.setValue(16000000)
        self.prox_scale.setToolTip('两只手共用固定色标：0 为蓝色，上限为粉色。\n读数变化较小时可调低上限；超过上限显示粉色。')
        controls.addWidget(self.prox_scale)
        controls.addStretch()
        save = QPushButton('保存掌部映射…')
        save.clicked.connect(self.save)
        controls.addWidget(save)
        layout.addLayout(controls)
        self.notice = label('掌部映射尚待核验；接近值未经距离标定。指尖与掌部使用各自的切向方向零位。', 'subtitle')
        self.notice.setWordWrap(True)
        layout.addWidget(self.notice)
        cards = QHBoxLayout()
        self.panels = {}
        for side in self.sides:
            panel = HandPanel(side, mapping[side], self.select_sensor)
            self.panels[side] = panel
            cards.addWidget(panel)
        layout.addLayout(cards)
        curve_controls = QHBoxLayout()
        curve_controls.addWidget(label('采样历史', 'section'))
        self.curve_side = QComboBox()
        for side in self.sides:
            self.curve_side.addItem(SIDE_LABELS[side], side)
        curve_controls.addWidget(self.curve_side)
        self.finger = QComboBox()
        self.finger.addItems(FINGER_NAMES)
        self.finger.setCurrentIndex(3)
        curve_controls.addWidget(self.finger)
        self.duration = QComboBox()
        for seconds in (30, 60):
            self.duration.addItem(f'{seconds} 秒', seconds)
        self.duration.setCurrentIndex(1)
        curve_controls.addWidget(self.duration)
        self.pause = QPushButton('暂停曲线')
        self.pause.setCheckable(True)
        self.pause.toggled.connect(lambda checked: self.pause.setText('恢复曲线' if checked else '暂停曲线'))
        curve_controls.addWidget(self.pause)
        baseline = QPushButton('设为接近基线')
        baseline.clicked.connect(self.set_baseline)
        baseline.setToolTip('记录所选手的当前五指接近值；显示 raw 与 Δraw，不改变设备数据')
        curve_controls.addWidget(baseline)
        clear = QPushButton('清除基线')
        clear.clicked.connect(self.clear_baseline)
        curve_controls.addWidget(clear)
        curve_controls.addStretch()
        layout.addLayout(curve_controls)
        plots = QHBoxLayout()
        self.force_plot = TrendPlot('法向力 / 切向力  ·  N')
        self.prox_plot = TrendPlot('接近值  ·  raw', proximity=True)
        plots.addWidget(self.force_plot)
        plots.addWidget(self.prox_plot)
        layout.addLayout(plots)
        layout.addWidget(label('曲线：青色 = 法向力  /  橙色 = 切向力  /  紫色 = 接近值    ·    仅新采样增加曲线点；默认触觉采集约 1 Hz', 'subtitle'))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)
        self.demo_timer = QTimer(self)
        if args.demo:
            self.demo_timer.timeout.connect(self.demo_sample)
            self.demo_timer.start(200)
            self.demo_sample()
        self.refresh()

    def set_visible_sides(self):
        if not hasattr(self, 'panels'):
            return
        selected = self.view.currentData()
        for side, panel in self.panels.items():
            panel.setVisible(selected in (side, 'both'))
        if selected in self.sides:
            self.curve_side.setCurrentIndex(self.sides.index(selected))

    def select_sensor(self, side, finger):
        self.curve_side.setCurrentIndex(self.sides.index(side))
        self.finger.setCurrentIndex(finger)

    def save(self):
        path, _ = QFileDialog.getSaveFileName(self, '保存掌部位置映射',
                    self.args.mapping_file or str(Path.cwd() / 'palm_mapping.json'), 'JSON (*.json)')
        if path:
            try:
                save_mapping(path, self.mapping)
            except OSError as exc:
                QMessageBox.warning(self, '保存失败', str(exc))
            else:
                self.notice.setText(f'已保存掌部映射：{path}；下次启动使用 --mapping-file 或 mapping_file:=。')

    def set_baseline(self):
        side = self.curve_side.currentData()
        sample, _, _ = self.store.snapshot(side)
        if freshness(sample, time.monotonic(), self.args.stale_after) != 'live':
            self.notice.setText('所选手没有新鲜有效数据，无法记录基线。')
            return
        self.panels[side].baseline = tuple(sample.proximity)
        self.notice.setText(f'{SIDE_LABELS[side]}接近基线已记录；数值保留 raw，曲线显示 Δraw。')

    def clear_baseline(self):
        self.panels[self.curve_side.currentData()].baseline = None
        self.notice.setText('所选手接近基线已清除，曲线显示原始值。')

    def demo_sample(self):
        now = time.monotonic()
        elapsed = now - self.started
        for side in self.sides:
            t = elapsed + (1.2 if side == 'right' else 0)
            normal = tuple(1.5 + 1.5 * math.sin(t * .8 + i) for i in range(5))
            tangential = tuple(.6 + .5 * math.cos(t + i) for i in range(5))
            self.store.push_touch(side, TouchSample(
                stamp=time.time(), received_at=now, valid=True, normal=normal,
                tangential=tangential, direction=tuple(int((t * 25 + i * 60) % 360) for i in range(5)),
                direction_valid=(True,) * 5,
                proximity=tuple(int(4500000 + 4000000 * math.sin(t * .5 + i)) for i in range(5)),
                palm=tuple((1. + .8 * math.sin(t + i), .25, int((t * 20 + i * 45) % 360)) for i in range(3)),
            ))
            self.store.push_status(side, HandStatus(True, False, False, '离线演示，无硬件连接', now))

    def refresh(self):
        now = time.monotonic()
        snapshots = {side: self.store.snapshot(side) for side in self.sides}
        for side, panel in self.panels.items():
            panel.refresh(*snapshots[side], now, self.args.stale_after,
                          self.force_scale.value(), self.prox_scale.value())
            panel.diagram.highlight = self.finger.currentIndex() if self.curve_side.currentData() == side else -1
        if self.bridge and self.bridge.error:
            self.notice.setText('ROS 订阅异常：' + self.bridge.error)
        if not self.pause.isChecked():
            side = self.curve_side.currentData()
            baseline = self.panels[side].baseline
            for plot in (self.force_plot, self.prox_plot):
                plot.now, plot.history = now, snapshots[side][2]
                plot.finger, plot.window = self.finger.currentIndex(), self.duration.currentData()
                plot.gap = self.args.stale_after
                plot.baseline = baseline[plot.finger] if baseline else 0
                plot.update()
            self.prox_plot.title = '接近值  ·  Δraw（相对基线）' if baseline else '接近值  ·  raw'

    def closeEvent(self, event):
        self.timer.stop()
        self.demo_timer.stop()
        if self.bridge:
            self.bridge.close()
        event.accept()


def parse_args(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    # Separate CLI options from ROS options so demo needs no ROS imports.
    if '--ros-args' in arguments:
        index = arguments.index('--ros-args')
        cli, ros_args = arguments[:index], arguments[index:]
    else:
        cli, ros_args = arguments, []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('left', 'right', 'both'), default='left')
    parser.add_argument('--demo', action='store_true', help='Synthetic local data; no ROS node or device access')
    parser.add_argument('--mapping-file', help='JSON palm group mapping, one permutation per hand')
    parser.add_argument('--stale-after', type=float, default=3., help='Data age limit in seconds, default 3')
    args = parser.parse_args(cli)
    if not math.isfinite(args.stale_after) or args.stale_after <= 0:
        parser.error('--stale-after must be finite and positive')
    return args, ros_args


def main(argv=None):
    args, ros_args = parse_args(argv)
    try:
        mapping = load_mapping(args.mapping_file)
    except (ValueError, OSError, TypeError) as exc:
        print(f'掌部映射读取失败：{exc}', file=sys.stderr)
        return 2
    app = QApplication([sys.argv[0]])
    app.setStyleSheet(STYLE)
    app.setFont(QFont('Noto Sans CJK SC', 10))
    store = SensorStore()
    bridge = None
    if not args.demo:
        from .ros_bridge import ROSBridge
        bridge = ROSBridge(store, ('left', 'right') if args.side == 'both' else (args.side,),
                           stale_after=args.stale_after, ros_args=ros_args)
        try:
            bridge.start()
        except Exception as exc:
            bridge.close()
            print(f'ROS 订阅启动失败：{exc}', file=sys.stderr)
            return 1
    window = TouchWindow(args, mapping, store, bridge)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.show()
    try:
        return app.exec_()
    finally:
        if bridge:
            bridge.close()


if __name__ == '__main__':
    sys.exit(main())
