"""Custom QPainter widgets for the Control Center (no extra plotting libraries needed)."""
import math
import time

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import (QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen,
                         QPolygonF, QRadialGradient, QLinearGradient)
from PyQt5.QtWidgets import QWidget

BG = QColor('#0b0f14')
PANEL = QColor('#10161d')
LINE = QColor('#1d2631')
LINE2 = QColor('#2a3542')
TEXT = QColor('#d6dee8')
DIM = QColor('#6f7f92')
FAINT = QColor('#3a4654')
ACCENT = QColor('#ff6b1a')
CYAN = QColor('#2fd4ff')
GREEN = QColor('#3ddc84')
RED = QColor('#ff4d5e')
YELLOW = QColor('#ffc940')
VIOLET = QColor('#a98bff')
MONO = 'DejaVu Sans Mono'


def font(size=9, bold=False):
    f = QFont(MONO, size)
    f.setStyleHint(QFont.Monospace)
    f.setBold(bold)
    return f


def cpen(color, width=1.0, style=Qt.SolidLine):
    p = QPen(QColor(color), width, style)
    p.setCosmetic(True)
    p.setCapStyle(Qt.RoundCap)
    p.setJoinStyle(Qt.RoundJoin)
    return p


def alpha(color, a):
    c = QColor(color)
    c.setAlphaF(a)
    return c


# ───────────────────────────── image conversion helpers ─────────────────────────────
_LUT = None


def occupancy_to_qimage(m):
    """nav_msgs/OccupancyGrid data → ARGB QImage (flipped so +y is up)."""
    global _LUT
    if _LUT is None:
        lut = np.zeros(256, np.uint32)
        free, occ = np.array([30, 41, 54]), np.array([236, 241, 246])
        for v in range(101):
            c = free + (occ - free) * (v / 100.0) ** 0.7
            lut[v] = 0xFF000000 | (int(c[0]) << 16) | (int(c[1]) << 8) | int(c[2])
        lut[255] = 0xFF121820            # -1 unknown
        _LUT = lut
    arr = np.frombuffer(m['data'], np.uint8)
    if arr.size != m['w'] * m['h']:
        return None
    img = _LUT[arr.reshape(m['h'], m['w'])][::-1].copy()
    q = QImage(img.data, m['w'], m['h'], 4 * m['w'], QImage.Format_ARGB32)
    return q.copy()


def camera_to_qimage(c):
    if c is None:
        return None
    if c['kind'] == 'jpeg':
        q = QImage.fromData(c['data'])
        return q if not q.isNull() else None
    if c['kind'] in ('rgb8', 'bgr8'):
        q = QImage(c['data'], c['w'], c['h'], c['step'], QImage.Format_RGB888).copy()
        return q.rgbSwapped() if c['kind'] == 'bgr8' else q
    if c['kind'] == 'mono8':
        return QImage(c['data'], c['w'], c['h'], c['step'], QImage.Format_Grayscale8).copy()
    return None


class Panel(QWidget):
    """Base: titled dark panel."""
    title = ''

    def __init__(self, title='', parent=None):
        super().__init__(parent)
        self.title = title
        self.s = None
        self.setMinimumSize(160, 120)

    def set_snapshot(self, s):
        self.s = s
        self.update()

    def begin(self):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        p.setPen(cpen(LINE, 1))
        p.setBrush(PANEL)
        p.drawRoundedRect(r, 8, 8)
        if self.title:
            p.setPen(Qt.NoPen)
            p.setBrush(ACCENT)
            p.drawRect(QRectF(12, 13, 5, 5))
            p.setPen(DIM)
            p.setFont(font(8, True))
            p.drawText(QPointF(24, 19), self.title)
        return p

    def body(self):
        return QRectF(8, 28, self.width() - 16, self.height() - 36)


# ───────────────────────────── MAP (like RViz top view) ─────────────────────────────
class MapView(Panel):
    goalRequested = pyqtSignal(float, float, float)
    poseRequested = pyqtSignal(float, float, float)
    followChanged = pyqtSignal(bool)

    def __init__(self, geom):
        super().__init__('MAP · SLAM · LIDAR')
        self.g = geom
        self.scale = 90.0
        self.cx = self.cy = 0.0
        self.follow = True
        self.map_img, self.map_seq, self.map_info = None, -1, None
        self.pan_start = None
        self.goal_drag = None
        self.goal = None
        self.setMouseTracking(True)
        self.mouse_w = None
        self.setMinimumSize(420, 360)

    def set_snapshot(self, s):
        self.s = s
        m = s.get('map')
        if m and m.get('seq') != self.map_seq:
            img = occupancy_to_qimage(m)
            if img is not None:
                self.map_img, self.map_seq, self.map_info = img, m['seq'], m
        if self.follow and s.get('pose'):
            x, y, _ = s['pose']
            self.cx += (x - self.cx) * 0.25
            self.cy += (y - self.cy) * 0.25
        self.update()

    def fit_map(self):
        if self.map_info:
            m = self.map_info
            self.cx, self.cy = m['ox'] + m['w'] * m['res'] / 2, m['oy'] + m['h'] * m['res'] / 2
            self.scale = 0.9 * min(self.width() / (m['w'] * m['res']), self.height() / (m['h'] * m['res']))
            self.set_follow(False)
            self.update()

    def set_follow(self, on):
        if on != self.follow:
            self.follow = on
            self.followChanged.emit(on)

    def w2s(self, x, y):
        return QPointF(self.width() / 2 + (x - self.cx) * self.scale,
                       self.height() / 2 - (y - self.cy) * self.scale)

    def s2w(self, p):
        return (self.cx + (p.x() - self.width() / 2) / self.scale,
                self.cy - (p.y() - self.height() / 2) / self.scale)

    # mouse: left-drag pan · wheel zoom · right-drag goal · shift+right-drag initial pose
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.pan_start = (e.pos(), self.cx, self.cy)
        elif e.button() == Qt.RightButton:
            self.goal_drag = [self.s2w(e.pos()), 0.0, bool(e.modifiers() & Qt.ShiftModifier)]

    def mouseMoveEvent(self, e):
        self.mouse_w = self.s2w(e.pos())
        if self.pan_start:
            p0, cx, cy = self.pan_start
            self.cx = cx - (e.pos().x() - p0.x()) / self.scale
            self.cy = cy + (e.pos().y() - p0.y()) / self.scale
            self.set_follow(False)
        if self.goal_drag:
            (gx, gy), _, _ = self.goal_drag
            wx, wy = self.mouse_w
            if math.hypot(wx - gx, wy - gy) > 0.05:
                self.goal_drag[1] = math.atan2(wy - gy, wx - gx)
        self.update()

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.pan_start = None
        elif e.button() == Qt.RightButton and self.goal_drag:
            (gx, gy), yaw, initial = self.goal_drag
            self.goal_drag = None
            if initial:
                self.poseRequested.emit(gx, gy, yaw)
            else:
                self.goal = (gx, gy, yaw)
                self.goalRequested.emit(gx, gy, yaw)
        self.update()

    def wheelEvent(self, e):
        before = self.s2w(e.pos())
        f = 1.15 if e.angleDelta().y() > 0 else 1 / 1.15
        self.scale = max(8.0, min(800.0, self.scale * f))
        after = self.s2w(e.pos())
        self.cx += before[0] - after[0]
        self.cy += before[1] - after[1]
        self.update()

    def paintEvent(self, _):
        p = self.begin()
        r = self.body()
        p.setClipRect(r)
        p.fillRect(r, BG)
        s = self.s or {}
        sc = self.scale
        # grid
        step = 1.0 if sc < 120 else 0.5
        x0, y1 = self.s2w(r.topLeft())
        x1, y0 = self.s2w(r.bottomRight())
        p.setPen(cpen(alpha(LINE2, 0.6), 1))
        gx = math.floor(x0 / step) * step
        while gx <= x1:
            a = self.w2s(gx, 0)
            p.drawLine(QPointF(a.x(), r.top()), QPointF(a.x(), r.bottom()))
            gx += step
        gy = math.floor(y0 / step) * step
        while gy <= y1:
            a = self.w2s(0, gy)
            p.drawLine(QPointF(r.left(), a.y()), QPointF(r.right(), a.y()))
            gy += step
        # occupancy grid
        if self.map_img is not None:
            m = self.map_info
            tl = self.w2s(m['ox'], m['oy'] + m['h'] * m['res'])
            p.drawImage(QRectF(tl.x(), tl.y(), m['w'] * m['res'] * sc, m['h'] * m['res'] * sc),
                        self.map_img)
        # origin axes
        o = self.w2s(0, 0)
        p.setPen(cpen(RED, 2))
        p.drawLine(o, self.w2s(0.4, 0))
        p.setPen(cpen(GREEN, 2))
        p.drawLine(o, self.w2s(0, 0.4))
        # trail
        trail = s.get('trail') or []
        if len(trail) > 1:
            path = QPainterPath(self.w2s(*trail[0]))
            for pt in trail[1::2]:
                path.lineTo(self.w2s(*pt))
            p.setPen(cpen(alpha(ACCENT, 0.55), 2))
            p.setBrush(Qt.NoBrush)
            p.drawPath(path)
        # Nav2 plan
        plan = s.get('plan')
        if plan and len(plan) > 1:
            path = QPainterPath(self.w2s(*plan[0]))
            for pt in plan[1:]:
                path.lineTo(self.w2s(*pt))
            p.setPen(cpen(CYAN, 2.2, Qt.DashLine))
            p.drawPath(path)
        pose = s.get('pose')
        # laser scan in world
        scan = s.get('scan')
        if pose and scan and scan['ranges']:
            x, y, yaw = pose
            lx = x + self.g['lidar_x'] * math.cos(yaw)
            ly = y + self.g['lidar_x'] * math.sin(yaw)
            a = np.asarray(scan['angles']) + yaw + self.g['lidar_yaw']
            rr = np.asarray(scan['ranges'])
            px = lx + rr * np.cos(a)
            py = ly + rr * np.sin(a)
            sx = self.width() / 2 + (px - self.cx) * sc
            sy = self.height() / 2 - (py - self.cy) * sc
            p.setPen(cpen(QColor(255, 77, 94), 3.2))
            p.drawPoints(QPolygonF([QPointF(a_, b_) for a_, b_ in zip(sx, sy)]))
        # robot
        if pose:
            self._draw_robot(p, *pose)
        # goal
        for g, col in ((self.goal, GREEN),):
            if g:
                self._arrow(p, g[0], g[1], g[2], col)
        if self.goal_drag:
            (gx_, gy_), yaw, initial = self.goal_drag
            self._arrow(p, gx_, gy_, yaw, VIOLET if initial else YELLOW)
        p.setClipping(False)
        # overlays
        p.setFont(font(8))
        p.setPen(DIM)
        frame = s.get('frame', 'odom')
        info = f'frame: {frame}'
        if self.map_info:
            m = self.map_info
            info += f'   map {m["w"]}×{m["h"]} @ {m["res"]:.2f} m'
        p.drawText(QPointF(r.left() + 8, r.bottom() - 8), info)
        if self.mouse_w:
            p.drawText(QRectF(r.right() - 200, r.bottom() - 20, 192, 16), Qt.AlignRight,
                       f'x {self.mouse_w[0]:+.2f}  y {self.mouse_w[1]:+.2f}')
        # scale bar
        bar = step * sc
        bx, by = r.right() - 18 - bar, r.top() + 18
        p.setPen(cpen(TEXT, 2))
        p.drawLine(QPointF(bx, by), QPointF(bx + bar, by))
        p.drawText(QPointF(bx, by + 14), f'{step:g} m')
        p.setPen(FAINT)
        p.drawText(QPointF(r.left() + 8, r.top() + 16),
                   'drag: pan · wheel: zoom · right-drag: Nav2 goal · shift+right-drag: initial pose')
        p.end()

    def _draw_robot(self, p, x, y, yaw):
        g = self.g
        L, T, R = g['wheelbase'], g['track'], g['wheel_radius']
        p.save()
        p.translate(self.w2s(x, y))
        p.rotate(-math.degrees(yaw))
        p.scale(self.scale, -self.scale)
        # glow
        rg = QRadialGradient(QPointF(L / 2, 0), 0.35)
        rg.setColorAt(0, alpha(ACCENT, 0.25))
        rg.setColorAt(1, alpha(ACCENT, 0.0))
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(rg))
        p.drawEllipse(QPointF(L / 2, 0), 0.35, 0.35)
        # wheels
        p.setBrush(QColor('#05070a'))
        p.setPen(cpen(FAINT, 1))
        steer = (self.s or {}).get('wheels') or {}
        for wx, wy, ang in ((0, T / 2, 0), (0, -T / 2, 0), (L, T / 2, steer.get('fl_steer', 0)),
                            (L, -T / 2, steer.get('fr_steer', 0))):
            p.save()
            p.translate(wx, wy)
            p.rotate(math.degrees(ang))
            p.drawRoundedRect(QRectF(-R, -0.013, 2 * R, 0.026), 0.005, 0.005)
            p.restore()
        # chassis
        p.setBrush(alpha(ACCENT, 0.9))
        p.setPen(cpen(QColor('#ffb37a'), 1.2))
        p.drawRoundedRect(QRectF(L / 2 - 0.135, -0.06, 0.27, 0.12), 0.015, 0.015)
        p.setBrush(QColor('#14532d'))
        p.setPen(Qt.NoPen)
        p.drawRect(QRectF(L / 2 - 0.09, -0.028, 0.085, 0.056))
        p.setBrush(QColor('#111'))
        p.drawEllipse(QPointF(g['lidar_x'], 0), 0.024, 0.024)
        # heading
        p.setBrush(TEXT)
        p.drawPolygon(QPolygonF([QPointF(L / 2 + 0.16, 0), QPointF(L / 2 + 0.11, 0.03),
                                 QPointF(L / 2 + 0.11, -0.03)]))
        p.restore()

    def _arrow(self, p, x, y, yaw, col):
        a = self.w2s(x, y)
        b = self.w2s(x + 0.35 * math.cos(yaw), y + 0.35 * math.sin(yaw))
        p.setPen(cpen(col, 2.5))
        p.setBrush(alpha(col, 0.25))
        p.drawEllipse(a, 7, 7)
        p.drawLine(a, b)
        ang = math.atan2(a.y() - b.y(), a.x() - b.x())
        for s_ in (0.45, -0.45):
            p.drawLine(b, QPointF(b.x() + 10 * math.cos(ang + s_), b.y() + 10 * math.sin(ang + s_)))


# ───────────────────────────── CAMERA ─────────────────────────────
class CameraView(Panel):
    def __init__(self):
        super().__init__('PI CAMERA')
        self.img, self.seq = None, -1

    def set_snapshot(self, s):
        self.s = s
        c = s.get('camera')
        if c and c.get('seq') != self.seq:
            self.seq = c['seq']
            q = camera_to_qimage(c)
            if q is not None:
                self.img = q
        self.update()

    def paintEvent(self, _):
        p = self.begin()
        r = self.body()
        p.fillRect(r, QColor('#05070a'))
        live = (self.s or {}).get('rates', {}).get('camera', 0) > 0.3
        if self.img is not None and live:
            iw, ih = self.img.width(), self.img.height()
            k = min(r.width() / iw, r.height() / ih)
            tr = QRectF(r.center().x() - iw * k / 2, r.center().y() - ih * k / 2, iw * k, ih * k)
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(tr, self.img)
            # crosshair
            p.setPen(cpen(alpha(TEXT, 0.35), 1))
            c = tr.center()
            p.drawLine(QPointF(c.x() - 12, c.y()), QPointF(c.x() + 12, c.y()))
            p.drawLine(QPointF(c.x(), c.y() - 12), QPointF(c.x(), c.y() + 12))
            p.setPen(RED)
            p.setFont(font(8, True))
            blink = int(time.time() * 2) % 2
            p.setBrush(RED if blink else Qt.NoBrush)
            p.drawEllipse(QPointF(r.left() + 14, r.top() + 13), 4, 4)
            p.drawText(QPointF(r.left() + 24, r.top() + 17), 'LIVE')
            p.setPen(DIM)
            p.drawText(QRectF(r.right() - 140, r.top() + 5, 132, 16), Qt.AlignRight,
                       f'{iw}×{ih}  {self.s["rates"]["camera"]:.0f} fps')
        else:
            p.setPen(FAINT)
            p.setFont(font(9))
            p.drawText(r, Qt.AlignCenter, 'NO CAMERA FRAMES\n/camera/image_raw[/compressed]')
        p.end()


# ───────────────────────────── VEHICLE (Ackermann geometry) ─────────────────────────────
class VehicleView(Panel):
    def __init__(self, geom):
        super().__init__('ACKERMANN · STEERING')
        self.g = geom

    def paintEvent(self, _):
        p = self.begin()
        r = self.body()
        p.setClipRect(r)
        g, s = self.g, self.s or {}
        L, T, R = g['wheelbase'], g['track'], g['wheel_radius']
        wh = s.get('wheels') or {}
        delta = wh.get('steer', 0.0)
        sc = min(r.height() / (L * 2.4), r.width() / (T * 3.6))
        cx, cy = r.center().x(), r.center().y() + L * sc * 0.15

        def P(x, y):
            return QPointF(cx - y * sc, cy - (x - L / 2) * sc)
        # ICR construction
        if abs(delta) > 0.01:
            rt = L / math.tan(delta)
            icr = P(0, rt)
            p.setPen(cpen(alpha(CYAN, 0.5), 1, Qt.DashLine))
            for pt in ((0, T / 2), (0, -T / 2), (L, T / 2), (L, -T / 2)):
                p.drawLine(icr, P(*pt))
            p.setPen(cpen(ACCENT, 2))
            p.setBrush(Qt.NoBrush)
            rad = abs(rt) * sc
            p.drawEllipse(icr, rad, rad)
        else:
            p.setPen(cpen(ACCENT, 2))
            p.drawLine(P(0, 0), P(L * 2, 0))
        # chassis
        p.setPen(cpen(LINE2, 1.2))
        p.setBrush(QColor('#161d26'))
        p.drawRoundedRect(QRectF(P(L / 2 + 0.135, 0.06), P(L / 2 - 0.135, -0.06)), 6, 6)
        p.setPen(cpen(QColor('#5b6672'), 3))
        p.drawLine(P(0, T / 2), P(0, -T / 2))

        def wheel(x, y, ang, pos):
            p.save()
            p.translate(P(x, y))
            p.rotate(-math.degrees(ang))
            wl, ww = 2 * R * sc, 0.026 * sc
            rect = QRectF(-ww / 2, -wl / 2, ww, wl)
            p.setPen(cpen(ACCENT if x == 0 else LINE2, 1.2))
            p.setBrush(QColor('#05070a'))
            p.drawRoundedRect(rect, 3, 3)
            p.setClipRect(rect)
            pitch = 6.0
            off = (pos * R * sc) % pitch
            p.setPen(cpen(alpha(TEXT, 0.18), 1.6))
            yy = -wl / 2 - pitch
            while yy < wl / 2 + pitch:
                p.drawLine(QPointF(-ww / 2, yy - off), QPointF(ww / 2, yy - off + 2))
                yy += pitch
            p.restore()
        wheel(0, T / 2, 0, wh.get('rl', 0))
        wheel(0, -T / 2, 0, wh.get('rr', 0))
        wheel(L, T / 2, wh.get('fl_steer', 0), wh.get('fl', 0))
        wheel(L, -T / 2, wh.get('fr_steer', 0), wh.get('fr', 0))
        p.setClipping(False)
        p.setFont(font(9, True))
        p.setPen(TEXT)
        p.drawText(QPointF(r.left() + 6, r.top() + 16), f'δ {math.degrees(delta):+5.1f}°')
        p.setFont(font(8))
        p.setPen(DIM)
        rad = f'{L / math.tan(abs(delta)):.2f} m' if abs(delta) > 0.005 else '∞'
        p.drawText(QPointF(r.left() + 6, r.top() + 30), f'R {rad}')
        p.drawText(QRectF(r.right() - 150, r.top() + 4, 144, 16), Qt.AlignRight,
                   f'L {math.degrees(wh.get("fl_steer", 0)):+.1f}°  R {math.degrees(wh.get("fr_steer", 0)):+.1f}°')
        p.end()


# ───────────────────────────── IMU attitude ─────────────────────────────
class AttitudeView(Panel):
    def __init__(self):
        super().__init__('IMU · ATTITUDE')

    def paintEvent(self, _):
        p = self.begin()
        r = self.body()
        imu = (self.s or {}).get('imu')
        roll, pitch, yaw = (imu['roll'], imu['pitch'], imu['yaw']) if imu else (0, 0, 0)
        rad = min(r.width() * 0.36, (r.height() - 34) * 0.48)
        c = QPointF(r.center().x(), r.top() + rad + 8)
        clip = QPainterPath()
        clip.addEllipse(c, rad, rad)
        p.save()
        p.setClipPath(clip)
        p.translate(c)
        p.rotate(-roll)
        po = max(-45, min(45, pitch)) * rad / 45
        p.fillRect(QRectF(-2 * rad, -2 * rad + po, 4 * rad, 2 * rad), QColor('#163a5e'))
        p.fillRect(QRectF(-2 * rad, po, 4 * rad, 2 * rad), QColor('#4a321c'))
        p.setPen(cpen('#ffffff', 1.5))
        p.drawLine(QPointF(-2 * rad, po), QPointF(2 * rad, po))
        p.setPen(cpen(alpha(TEXT, 0.6), 1))
        p.setFont(font(7))
        for d in (-20, -10, 10, 20):
            yy = po - d * rad / 45
            w_ = rad * (0.25 if d % 20 else 0.4)
            p.drawLine(QPointF(-w_, yy), QPointF(w_, yy))
            p.drawText(QPointF(w_ + 3, yy + 3), str(abs(d)))
        p.restore()
        p.setPen(cpen(LINE2, 2))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(c, rad, rad)
        p.setPen(cpen(YELLOW, 3))
        p.drawLine(QPointF(c.x() - rad * 0.45, c.y()), QPointF(c.x() - rad * 0.12, c.y()))
        p.drawLine(QPointF(c.x() + rad * 0.12, c.y()), QPointF(c.x() + rad * 0.45, c.y()))
        p.drawPoint(c)
        # heading tape
        ty = r.bottom() - 22
        tape = QRectF(r.left() + 6, ty, r.width() - 12, 20)
        p.setPen(cpen(LINE, 1))
        p.setBrush(QColor('#0b1016'))
        p.drawRoundedRect(tape, 4, 4)
        p.save()
        p.setClipRect(tape)
        ppd = tape.width() / 90
        p.setFont(font(7))
        for d in range(int(yaw) - 50, int(yaw) + 51):
            if d % 5:
                continue
            x = tape.center().x() - (d - yaw) * ppd
            p.setPen(cpen(DIM, 1))
            p.drawLine(QPointF(x, ty), QPointF(x, ty + (8 if d % 15 == 0 else 4)))
            if d % 30 == 0:
                p.drawText(QRectF(x - 20, ty + 7, 40, 12), Qt.AlignCenter, f'{(d + 180) % 360 - 180}°')
        p.restore()
        p.setPen(Qt.NoPen)
        p.setBrush(ACCENT)
        cx = tape.center().x()
        p.drawPolygon(QPolygonF([QPointF(cx, ty + 4), QPointF(cx - 5, ty - 4), QPointF(cx + 5, ty - 4)]))
        p.setFont(font(8))
        p.setPen(TEXT if imu else RED)
        p.drawText(QPointF(r.left() + 4, r.top() + 12), f'R {roll:+.1f}°' if imu else 'no /imu')
        p.drawText(QPointF(r.left() + 4, r.top() + 25), f'P {pitch:+.1f}°' if imu else '')
        if imu:
            p.drawText(QRectF(r.right() - 90, r.top(), 86, 14), Qt.AlignRight, f'Y {yaw:+.1f}°')
            p.setPen(DIM)
            p.drawText(QRectF(r.right() - 90, r.top() + 13, 86, 14), Qt.AlignRight, f'ωz {imu["gz"]:+.2f}')
        p.end()


# ───────────────────────────── speed gauge + wheel bars ─────────────────────────────
class DriveGauge(Panel):
    def __init__(self, geom):
        super().__init__('DRIVE')
        self.g = geom

    def paintEvent(self, _):
        p = self.begin()
        r = self.body()
        s = self.s or {}
        o, d, wh, b = s.get('odom') or {}, s.get('debug') or {}, s.get('wheels') or {}, s.get('battery')
        mx = self.g['max_speed']
        v, vt = o.get('v', 0.0), d.get('v_target', s.get('cmd', (0, 0))[0])
        rad = max(30.0, min(r.width() * 0.16, r.height() * 0.40))
        c = QPointF(r.left() + rad + 16, r.top() + rad + 6)
        a0, span = 225, -270
        arc = QRectF(c.x() - rad, c.y() - rad, 2 * rad, 2 * rad)
        p.setPen(cpen(QColor('#18202a'), 8))
        p.drawArc(arc, a0 * 16, span * 16)
        frac = max(-1, min(1, v / mx))
        p.setPen(cpen(ACCENT if v >= 0 else CYAN, 8))
        p.drawArc(arc, int((a0 + span / 2) * 16), int(-frac * span / 2 * 16))
        tf = max(-1, min(1, vt / mx))
        ta = math.radians(a0 + span / 2 + tf * span / 2)     # same direction as the value arc
        p.setPen(Qt.NoPen)
        p.setBrush(TEXT)
        p.drawEllipse(QPointF(c.x() + math.cos(ta) * (rad + 8), c.y() - math.sin(ta) * (rad + 8)), 3, 3)
        p.setPen(TEXT)
        p.setFont(font(13, True))
        p.drawText(QRectF(c.x() - 60, c.y() - 14, 120, 22), Qt.AlignCenter, f'{v:+.2f}')
        p.setFont(font(7))
        p.setPen(DIM)
        p.drawText(QRectF(c.x() - 60, c.y() + 8, 120, 12), Qt.AlignCenter, 'm/s')
        p.drawText(QRectF(c.x() - 60, c.y() + rad - 4, 120, 12), Qt.AlignCenter, f'tgt {vt:+.2f}')
        x_info = c.x() + rad + 14
        p.drawText(QPointF(x_info, r.top() + 14), f'ω  {o.get("w", 0.0):+.2f} rad/s')
        # bars
        x0 = c.x() + rad + 14
        bw = r.right() - x0 - 52
        rmax = mx / self.g['wheel_radius'] * 60 / (2 * math.pi)
        rows = [('DUTY L', d.get('duty_l', 0.0), 1.0, ACCENT, '{:+.0%}'),
                ('DUTY R', d.get('duty_r', 0.0), 1.0, ACCENT, '{:+.0%}'),
                ('RPM L', wh.get('rl_vel', 0.0) * 60 / (2 * math.pi), rmax, CYAN, '{:+.0f}'),
                ('RPM R', wh.get('rr_vel', 0.0) * 60 / (2 * math.pi), rmax, CYAN, '{:+.0f}')]
        y = r.top() + 24
        rowh = max(14.0, (r.height() - 44) / 4)
        p.setFont(font(7))
        for name, val, vmax, col, fmt in rows:
            p.setPen(DIM)
            p.drawText(QPointF(x0, y + 9), name)
            br = QRectF(x0 + 52, y + 2, bw - 52, 7)
            p.setPen(cpen(LINE, 1))
            p.setBrush(QColor('#0a0f15'))
            p.drawRoundedRect(br, 2, 2)
            f = max(-1, min(1, val / vmax))
            mid = br.center().x()
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawRect(QRectF(mid, br.top(), f * br.width() / 2, br.height()).normalized())
            p.setPen(TEXT)
            p.drawText(QRectF(br.right() + 4, y - 2, 48, 14), Qt.AlignRight, fmt.format(val))
            y += rowh
        # battery
        p.setPen(DIM)
        p.drawText(QPointF(x0, y + 9), 'BATTERY')
        if b:
            pct = max(0.0, min(1.0, b.get('pct', 0)))
            col = RED if pct < 0.15 else YELLOW if pct < 0.35 else GREEN
            br = QRectF(x0 + 52, y + 1, bw - 52, 9)
            p.setPen(cpen(LINE2, 1))
            p.setBrush(Qt.NoBrush)
            p.drawRoundedRect(br, 2, 2)
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawRect(QRectF(br.left() + 1, br.top() + 1, (br.width() - 2) * pct, br.height() - 2))
            p.setPen(col)
            p.drawText(QRectF(br.right() + 4, y - 2, 48, 14), Qt.AlignRight, f'{b["v"]:.2f}V')
        else:
            p.setPen(FAINT)
            p.drawText(QPointF(x0 + 60, y + 10), '—')
        p.end()


# ───────────────────────────── telemetry chart ─────────────────────────────
class ChartView(Panel):
    def __init__(self, geom):
        super().__init__('TELEMETRY · 30 s')
        self.g = geom

    def paintEvent(self, _):
        p = self.begin()
        r = self.body().adjusted(34, 10, -6, -14)
        hist = (self.s or {}).get('history') or []
        now = time.monotonic()
        mx = self.g['max_speed']
        mw = max([1.0] + [abs(h[3]) for h in hist] + [abs(h[4]) for h in hist if h[4] is not None])
        p.setPen(cpen(LINE, 1))
        for i in range(5):
            y = r.top() + r.height() * i / 4
            p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
        p.setFont(font(7))
        p.setPen(DIM)
        p.drawText(QRectF(r.left() - 34, r.top() - 6, 30, 12), Qt.AlignRight, f'{mx:.2f}')
        p.drawText(QRectF(r.left() - 34, r.center().y() - 6, 30, 12), Qt.AlignRight, '0')
        p.drawText(QRectF(r.left() - 34, r.bottom() - 6, 30, 12), Qt.AlignRight, f'-{mx:.2f}')

        def X(t):
            return r.right() - (now - t) / 30.0 * r.width()

        def line(idx, scale, col, w=1.4, style=Qt.SolidLine):
            path, started = QPainterPath(), False
            for h in hist:
                if now - h[0] > 30 or h[idx] is None:
                    continue
                pt = QPointF(X(h[0]), r.center().y() - h[idx] / scale * r.height() / 2)
                if started:
                    path.lineTo(pt)
                else:
                    path.moveTo(pt)
                    started = True
            p.setPen(cpen(col, w, style))
            p.setBrush(Qt.NoBrush)
            p.drawPath(path)
        line(1, mx, FAINT, 1.5, Qt.DashLine)
        line(3, mw, CYAN)
        line(4, mw, VIOLET)
        line(2, mx, ACCENT, 2.2)
        lx = r.right() - 300
        for i, (name, col) in enumerate((('v target', FAINT), ('v meas', ACCENT),
                                         ('ω odom', CYAN), ('ω imu', VIOLET))):
            x = lx + i * 75
            p.setPen(cpen(col, 2))
            p.drawLine(QPointF(x, r.top() - 14), QPointF(x + 14, r.top() - 14))
            p.setPen(DIM)
            p.drawText(QPointF(x + 18, r.top() - 11), name)
        p.end()


class HealthBar(QWidget):
    """Row of topic-rate chips."""
    NAMES = (('odom', 'odom'), ('joint_states', 'joints'), ('scan', 'scan'), ('imu', 'imu'),
             ('map', 'map'), ('camera', 'cam'), ('tf', 'tf'), ('battery', 'batt'))

    def __init__(self):
        super().__init__()
        self.rates = {}
        self.setMinimumHeight(26)
        self.setMinimumWidth(560)

    def set_rates(self, rates):
        self.rates = rates
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setFont(font(8))
        x = self.width()
        for key, name in reversed(self.NAMES):
            hz = self.rates.get(key, 0.0)
            txt = f'{name} {hz:.0f}' if hz >= 1 else f'{name} {hz:.1f}'
            w = p.fontMetrics().horizontalAdvance(txt) + 26
            x -= w + 6
            rr = QRectF(x, 3, w, 20)
            p.setPen(cpen(LINE2, 1))
            p.setBrush(QColor('#0d1218'))
            p.drawRoundedRect(rr, 10, 10)
            ok = hz > 0.2 or (key == 'map' and hz > 0.0)
            col = GREEN if ok else (FAINT if key in ('map', 'battery', 'camera') else RED)
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawEllipse(QPointF(x + 11, 13), 3.5, 3.5)
            p.setPen(TEXT if ok else DIM)
            p.drawText(QRectF(x + 18, 3, w - 20, 20), Qt.AlignVCenter, txt)
        p.end()


__all__ = ['MapView', 'CameraView', 'VehicleView', 'AttitudeView', 'DriveGauge', 'ChartView',
           'HealthBar', 'QLinearGradient']
