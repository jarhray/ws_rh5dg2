"""Qt-only drawing widgets; all access happens on the GUI thread."""
import math
import time

from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QLinearGradient, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QWidget

from .mapping import POSITIONS

FINGER_NAMES = ('小指', '无名指', '中指', '食指', '拇指')
TEAL = '#4de0c0'
VIOLET = '#b49aff'
AMBER = '#ffc16e'
MUTED = '#8d9eaf'
PROXIMITY_STOPS = ((0., '#3b82f6'), (.5, '#a78bfa'), (1., '#ff6b9d'))
INACTIVE_COLOR = '#536271'


def number(value, digits=2):
    return f'{value:.{digits}f}' if math.isfinite(value) else '—'


def display_direction(raw_degrees, *, palm):
    """Finger and palm sensors have opposite direction zero points."""
    return (raw_degrees + (180 if palm else 0)) % 360


def force_color(value, maximum):
    if not math.isfinite(value):
        return QColor('#5b6977')
    ratio = max(0., min(1., value / maximum))
    lo, hi = QColor(TEAL), QColor(AMBER)
    return QColor(*(round(a + (b - a) * ratio) for a, b in
                    zip(lo.getRgb()[:3], hi.getRgb()[:3])))


def proximity_color(value, maximum, *, live=True):
    """A fixed raw-value scale shared by every finger, table and legend."""
    if not live or not math.isfinite(value) or not math.isfinite(maximum) or maximum <= 0:
        return QColor(INACTIVE_COLOR)
    ratio = max(0., min(1., value / maximum))
    for (start, low), (end, high) in zip(PROXIMITY_STOPS, PROXIMITY_STOPS[1:]):
        if ratio <= end:
            amount = (ratio - start) / (end - start)
            return QColor(*(round(a + (b - a) * amount) for a, b in
                            zip(QColor(low).getRgb()[:3], QColor(high).getRgb()[:3])))


class ProximityLegend(QWidget):
    def __init__(self):
        super().__init__()
        self.maximum = 16000000.
        self.setFixedHeight(30)
        self.setToolTip('指尖外环与接近数值共用色标：蓝色为低读数，粉色为高读数。\n颜色按原始值显示；设定基线后仍使用 raw 色标。')

    def set_maximum(self, value):
        if self.maximum != value:
            self.maximum = value
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setFont(QFont('Noto Sans CJK SC', 9))
        painter.setPen(QColor(MUTED))
        painter.drawText(QRectF(0, 0, 116, 30), Qt.AlignVCenter, '接近 raw   0')
        rect = QRectF(118, 9, max(1, self.width() - 224), 12)
        gradient = QLinearGradient(rect.topLeft(), rect.topRight())
        for position, color in PROXIMITY_STOPS:
            gradient.setColorAt(position, QColor(color))
        painter.setPen(Qt.NoPen)
        painter.setBrush(gradient)
        painter.drawRoundedRect(rect, 4, 4)
        painter.setPen(QColor(MUTED))
        painter.drawText(QRectF(rect.right() + 8, 0, 98, 30), Qt.AlignVCenter | Qt.AlignRight,
                         f'{self.maximum:,.0f}')


class HandDiagram(QWidget):
    selected = pyqtSignal(int)
    TIPS = ((386, 199), (310, 125), (235, 83), (160, 130), (66, 322))
    PALM = ((183, 422), (268, 395), (353, 422))

    def __init__(self, side, mapping):
        super().__init__()
        self.side, self.mapping = side, mapping
        self.sample = None
        self.live = False
        self.force_max = 10.
        self.proximity_max = 16000000.
        self.highlight = 3
        self.setMinimumSize(260, 320)
        self.setToolTip('掌心朝向观察者；点击指尖选择曲线。\n指尖原始 0° 朝上，掌部原始 0° 朝下。显示角度以上方为 0°、顺时针增加。')

    def screen_point(self, point):
        x, y = point
        if self.side == 'right':
            x = 470 - x
        return QPointF(x, y)

    def mousePressEvent(self, event):
        scale = min(self.width() / 470, self.height() / 565)
        origin = QPointF((self.width() - 470 * scale) / 2, (self.height() - 565 * scale) / 2)
        for index, point in enumerate(self.TIPS):
            target = self.screen_point(point) * scale + origin
            if (target - event.localPos()).manhattanLength() < 48 * scale:
                self.selected.emit(index)
                break

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        scale = min(self.width() / 470, self.height() / 565)
        painter.translate((self.width() - 470 * scale) / 2, (self.height() - 565 * scale) / 2)
        painter.scale(scale, scale)
        painter.setFont(QFont('Noto Sans CJK SC', 11))
        painter.save()
        if self.side == 'right':
            painter.translate(470, 0)
            painter.scale(-1, 1)
        # Schematic open palm, with individual fingers merged into the palm.
        path = QPainterPath(QPointF(175, 530))
        path.lineTo(148, 464)
        path.cubicTo(120, 428, 69, 387, 42, 344)
        path.cubicTo(20, 311, 55, 285, 82, 311)
        path.lineTo(128, 356)
        path.lineTo(131, 137)
        path.cubicTo(131, 98, 189, 98, 189, 137)
        path.lineTo(194, 279)
        path.lineTo(205, 88)
        path.cubicTo(205, 44, 266, 44, 266, 88)
        path.lineTo(270, 279)
        path.lineTo(280, 130)
        path.cubicTo(280, 89, 340, 89, 340, 130)
        path.lineTo(343, 292)
        path.lineTo(357, 202)
        path.cubicTo(359, 161, 413, 166, 414, 205)
        path.lineTo(410, 385)
        path.cubicTo(409, 450, 359, 488, 347, 530)
        path.closeSubpath()
        painter.setPen(QPen(QColor('#3a5265'), 2))
        painter.setBrush(QColor('#152b3a'))
        painter.drawPath(path)
        painter.setPen(QPen(QColor('#274456'), 2))
        painter.drawLine(QPointF(162, 350), QPointF(375, 340))
        painter.drawLine(QPointF(183, 478), QPointF(346, 478))
        painter.restore()
        for index, tip in enumerate(self.TIPS):
            pos = self.screen_point(tip)
            normal = self.sample.normal[index] if self.sample else float('nan')
            tangent = self.sample.tangential[index] if self.sample else float('nan')
            direction = self.sample.direction[index] if self.sample else 0
            valid_direction = self.sample and self.sample.direction_valid[index]
            proximity = self.sample.proximity[index] if self.sample else 0
            ratio = min(1., max(0., proximity / self.proximity_max))
            painter.setPen(QPen(proximity_color(proximity, self.proximity_max, live=self.live),
                                4 + 5 * ratio if self.live else 4))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(pos, 29, 29)
            self.sensor(painter, pos, normal, tangent, direction, valid_direction,
                        index == self.highlight, palm=False)
            self.text(painter, QRectF(pos.x() - 44, pos.y() - 60, 88, 25), FINGER_NAMES[index], '#dce8f1')
            self.text(painter, QRectF(pos.x() - 47, pos.y() + 35, 94, 25), f'{number(normal)} N', MUTED)
        for group, position in enumerate(self.mapping):
            pos = self.screen_point(self.PALM[POSITIONS.index(position)])
            values = self.sample.palm[group] if self.sample else (float('nan'), float('nan'), 65535)
            self.sensor(painter, pos, *values, 0 <= values[2] <= 359 and math.isfinite(values[1]),
                        False, palm=True)
            self.text(painter, QRectF(pos.x() - 40, pos.y() + 25, 80, 25), f'掌 {group + 1}', MUTED)
        self.text(painter, QRectF(70, 538, 330, 25), '掌心视图 · 位置待实物核验', MUTED)

    def sensor(self, painter, pos, normal, tangent, direction, direction_valid, selected, *, palm):
        color = force_color(normal, self.force_max) if self.live else QColor('#536271')
        painter.setBrush(color)
        painter.setPen(QPen(QColor('#ffffff') if selected else QColor('#152b3a'), 3 if selected else 1))
        painter.drawEllipse(pos, 19, 19)
        if self.live and direction_valid and math.isfinite(tangent) and tangent > 0:
            # Local schematic convention only; do not mirror the angle with the silhouette.
            radians = math.radians(display_direction(direction, palm=palm))
            length = 22 + 24 * min(1., tangent / self.force_max)
            end = pos + QPointF(math.sin(radians) * length, -math.cos(radians) * length)
            painter.setPen(QPen(QColor('#fff3d8'), 2.5))
            painter.drawLine(pos, end)
            for offset in (-0.5, 0.5):
                painter.drawLine(end, end - QPointF(math.sin(radians + offset) * 9,
                                                    -math.cos(radians + offset) * 9))

    @staticmethod
    def text(painter, rect, text, color):
        painter.setPen(QColor(color))
        painter.drawText(rect, Qt.AlignCenter, text)


class TrendPlot(QWidget):
    def __init__(self, title, proximity=False):
        super().__init__()
        self.title, self.proximity = title, proximity
        self.history = ()
        self.finger = 3
        self.window = 60.
        self.gap = 3.
        self.baseline = 0.
        self.now = time.monotonic()
        self.setMinimumHeight(165)
        self.setToolTip('圆点为实际收到的采样；缺失或过期区间断开。时间轴为本机接收时间。')

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#101f2c'))
        p.setFont(QFont('Noto Sans CJK SC', 9))
        p.setPen(QColor('#dce8f1'))
        p.drawText(12, 22, self.title)
        rect = QRectF(76, 42, max(1, self.width() - 96), max(1, self.height() - 72))
        series = [([], VIOLET)] if self.proximity else [([], TEAL), ([], AMBER)]
        for sample in self.history:
            age = sample.received_at - self.now
            if not (-self.window <= age <= 0):
                continue
            values = ((sample.proximity[self.finger] - self.baseline,) if self.proximity else
                      (sample.normal[self.finger], sample.tangential[self.finger]))
            for (points, _), value in zip(series, values):
                points.append((age, value))
        values = [v for points, _ in series for _, v in points if math.isfinite(v)]
        low = min([0.] + values)
        high = max([1.] + values)
        high += (high - low) * 0.1
        for i in range(3):
            y = rect.top() + i * rect.height() / 2
            p.setPen(QColor('#273b4c'))
            p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            p.setPen(QColor(MUTED))
            value = high - i * (high - low) / 2
            label = f'{value:.2g}' if abs(value) >= 10000 else f'{value:.1f}'
            p.drawText(QRectF(0, y - 10, 66, 20), Qt.AlignRight | Qt.AlignVCenter, label)
        p.drawText(QRectF(rect.left(), rect.bottom() + 6, rect.width(), 20), Qt.AlignLeft, f'−{self.window:g} s')
        p.drawText(QRectF(rect.left(), rect.bottom() + 6, rect.width(), 20), Qt.AlignRight, '现在')
        p.save()
        p.setClipRect(rect.adjusted(-3, -3, 3, 3))
        for points, color in series:
            p.setPen(QPen(QColor(color), 1.8))
            p.setBrush(QColor(color))
            previous = None
            for age, value in points:
                if not math.isfinite(value):
                    previous = None
                    continue
                point = QPointF(rect.right() + age / self.window * rect.width(),
                                rect.bottom() - (value - low) / (high - low) * rect.height())
                if previous is not None and age - previous[0] <= self.gap:
                    p.drawLine(previous[1], point)
                p.drawEllipse(point, 2.5, 2.5)
                previous = age, point
        p.restore()
        if not values:
            p.setPen(QColor(MUTED))
            p.drawText(rect, Qt.AlignCenter, '等待新的有效采样')
