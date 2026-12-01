#!/usr/bin/env python3
"""Ackermann Bot – Control Center (PyQt5).

  ros2 run ackermann_bot control_center            # live ROS 2 data
  ros2 run ackermann_bot control_center --demo     # built-in simulator, no ROS needed

Map (SLAM occupancy grid + LiDAR + path + Nav2 plan), camera, IMU, Ackermann steering view,
drive gauges, telemetry, teleop (WASD / arrows / on-screen pad), E-STOP, one-click launch of
robot / simulation / SLAM / localization / Nav2, map saving, and a topic inspector.
"""
import argparse
import math
import os
import shlex
import signal
import sys
import time

from PyQt5.QtCore import QObject, QProcess, Qt, QTimer, pyqtSignal, QEvent
from PyQt5.QtWidgets import (QApplication, QCheckBox, QFileDialog, QGridLayout, QHBoxLayout,
                             QHeaderView, QLabel, QLineEdit, QMainWindow, QPlainTextEdit,
                             QPushButton, QSlider, QSplitter, QTableWidget, QTableWidgetItem,
                             QTabWidget, QVBoxLayout, QWidget, QGroupBox, QSizePolicy)

from ackermann_bot.gui.model import load_geometry
from ackermann_bot.gui.widgets import (MapView, CameraView, VehicleView, AttitudeView, DriveGauge,
                                       ChartView, HealthBar)

STYLE = """
QWidget { background: #0b0f14; color: #d6dee8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; }
QMainWindow::separator, QSplitter::handle { background: #1d2631; width: 4px; height: 4px; }
QTabWidget::pane { border: 1px solid #1d2631; border-radius: 6px; top: -1px; background: #10161d; }
QTabBar::tab { background: #0d1218; color: #6f7f92; padding: 6px 14px; border: 1px solid #1d2631;
               border-bottom: none; border-top-left-radius: 6px; border-top-right-radius: 6px; margin-right: 2px; }
QTabBar::tab:selected { color: #d6dee8; background: #10161d; border-color: #2a3542; }
QPushButton { background: #151c25; border: 1px solid #2a3542; border-radius: 6px; padding: 6px 10px; }
QPushButton:hover { border-color: #ff6b1a; }
QPushButton:pressed, QPushButton:checked { background: #ff6b1a; color: #0b0f14; border-color: #ff6b1a; }
QPushButton#estop { background: #ff4d5e; color: white; font-weight: bold; font-size: 13px;
                    padding: 8px 18px; border: none; letter-spacing: 2px; }
QPushButton#estop:checked { background: #2a0f13; color: #ff4d5e; border: 2px solid #ff4d5e; }
QLineEdit, QPlainTextEdit, QTableWidget { background: #0d1218; border: 1px solid #1d2631; border-radius: 4px;
                                          selection-background-color: #ff6b1a; }
QHeaderView::section { background: #10161d; color: #6f7f92; border: none; padding: 4px; }
QGroupBox { border: 1px solid #1d2631; border-radius: 6px; margin-top: 14px; padding-top: 6px; background: #10161d; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #6f7f92; padding: 0 4px; }
QSlider::groove:horizontal { height: 4px; background: #1d2631; border-radius: 2px; }
QSlider::handle:horizontal { background: #ff6b1a; width: 14px; margin: -6px 0; border-radius: 7px; }
QCheckBox::indicator { width: 14px; height: 14px; border: 1px solid #2a3542; border-radius: 3px; background: #0d1218; }
QCheckBox::indicator:checked { background: #ff6b1a; border-color: #ff6b1a; }
QStatusBar { background: #0b0f14; color: #6f7f92; border-top: 1px solid #1d2631; }
QLabel#badge { border: 1px solid #a98bff; color: #a98bff; border-radius: 4px; padding: 2px 8px; }
QLabel#badge[ros="true"] { border-color: #3ddc84; color: #3ddc84; }
"""


class LogBus(QObject):
    message = pyqtSignal(str)


class ProcessManager(QObject):
    """Starts/stops `ros2 launch …` processes from the GUI and pipes their output to the log."""
    changed = pyqtSignal()

    def __init__(self, log):
        super().__init__()
        self.log = log
        self.procs = {}

    def running(self, name):
        p = self.procs.get(name)
        return p is not None and p.state() != QProcess.NotRunning

    def start(self, name, argv):
        if self.running(name):
            return
        p = QProcess(self)
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(lambda n=name, pr=p: self._out(n, pr))
        p.finished.connect(lambda code, _st, n=name: (self.log(f'[{n}] exited ({code})'),
                                                      self.changed.emit()))
        p.errorOccurred.connect(lambda err, n=name: (self.log(f'[{n}] failed to start ({err}) – '
                                                              'is ROS 2 sourced?'), self.changed.emit()))
        self.log(f'[{name}] $ {" ".join(shlex.quote(a) for a in argv)}')
        p.start(argv[0], argv[1:])
        self.procs[name] = p
        self.changed.emit()

    def stop(self, name):
        p = self.procs.get(name)
        if p and p.state() != QProcess.NotRunning:
            try:
                os.kill(int(p.processId()), signal.SIGINT)      # ros2 launch shuts down cleanly on SIGINT
            except Exception:
                p.terminate()
            QTimer.singleShot(8000, lambda: p.kill() if p.state() != QProcess.NotRunning else None)
            self.log(f'[{name}] stopping…')

    def stop_all(self):
        for n in list(self.procs):
            self.stop(n)

    def _out(self, name, p):
        txt = bytes(p.readAllStandardOutput()).decode(errors='replace').rstrip()
        for line in txt.splitlines()[-40:]:
            self.log(f'[{name}] {line}')


class ControlCenter(QMainWindow):
    def __init__(self, backend_factory, demo):
        super().__init__()
        self.setWindowTitle('Ackermann Bot · Control Center')
        self.resize(1680, 1000)
        self.g = load_geometry()
        self.bus = LogBus()
        self.bus.message.connect(self._append_log)
        self.backend = backend_factory(self.bus.message.emit)
        self.demo = demo
        self.keys = set()
        self.pad = set()
        self.teleop_was_active = False
        self.procs = ProcessManager(self.bus.message.emit)
        self.procs.changed.connect(self._refresh_proc_buttons)
        self._build()
        self.backend.start()
        self.t_ui = QTimer(self, timeout=self._tick, interval=33)
        self.t_ui.start()
        self.t_cmd = QTimer(self, timeout=self._teleop_tick, interval=100)
        self.t_cmd.start()
        self.t_slow = QTimer(self, timeout=self._slow_tick, interval=500)
        self.t_slow.start()
        QApplication.instance().installEventFilter(self)

    # ─────────────────────────── layout ───────────────────────────
    def _build(self):
        root = QWidget()
        v = QVBoxLayout(root)
        v.setContentsMargins(10, 8, 10, 6)
        v.setSpacing(8)

        hdr = QHBoxLayout()
        logo = QLabel('■')
        logo.setStyleSheet('color:#ff6b1a;font-size:18px;')
        title = QLabel('ACKERMANN BOT  <span style="color:#6f7f92">// CONTROL CENTER</span>')
        title.setStyleSheet('font-size:15px;font-weight:bold;letter-spacing:2px;')
        self.badge = QLabel(self.backend.name)
        self.badge.setObjectName('badge')
        self.badge.setProperty('ros', 'false' if self.demo else 'true')
        self.health = HealthBar()
        self.estop_btn = QPushButton('E-STOP')
        self.estop_btn.setObjectName('estop')
        self.estop_btn.setCheckable(True)
        self.estop_btn.toggled.connect(self._estop)
        for w in (logo, title, self.badge):
            hdr.addWidget(w)
        hdr.addStretch(1)
        hdr.addWidget(self.health, 3)
        hdr.addWidget(self.estop_btn)
        v.addLayout(hdr)

        split = QSplitter(Qt.Horizontal)
        self.map = MapView(self.g)
        self.map.goalRequested.connect(self.backend.send_goal)
        self.map.poseRequested.connect(self.backend.set_initial_pose)
        self.map.followChanged.connect(lambda on: self.follow_cb.setChecked(on))
        split.addWidget(self.map)

        right = QWidget()
        grid = QGridLayout(right)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(8)
        self.camera = CameraView()
        self.vehicle = VehicleView(self.g)
        self.attitude = AttitudeView()
        self.drive = DriveGauge(self.g)
        self.chart = ChartView(self.g)
        grid.addWidget(self.camera, 0, 0, 1, 2)
        grid.addWidget(self.vehicle, 1, 0)
        grid.addWidget(self.attitude, 1, 1)
        grid.addWidget(self.drive, 2, 0, 1, 2)
        grid.addWidget(self.chart, 3, 0, 1, 2)
        for r_, s_ in ((0, 5), (1, 4), (2, 3), (3, 3)):
            grid.setRowStretch(r_, s_)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([980, 680])

        vsplit = QSplitter(Qt.Vertical)
        vsplit.addWidget(split)
        vsplit.addWidget(self._build_tabs())
        vsplit.setSizes([760, 230])
        v.addWidget(vsplit, 1)
        self.setCentralWidget(root)
        self.statusBar().showMessage('ready')
        self.panels = (self.map, self.camera, self.vehicle, self.attitude, self.drive, self.chart)

    def _build_tabs(self):
        tabs = QTabWidget()
        # ── Drive ──
        drive = QWidget()
        h = QHBoxLayout(drive)
        padbox = QGroupBox('TELEOP  (W A S D / arrows · Space = E-STOP)')
        pg = QGridLayout(padbox)
        arrows = {(0, 0): ('↖', (1, 1)), (0, 1): ('▲', (1, 0)), (0, 2): ('↗', (1, -1)),
                  (1, 0): ('◀', (0, 1)), (1, 1): ('■', (0, 0)), (1, 2): ('▶', (0, -1)),
                  (2, 0): ('↙', (-1, 1)), (2, 1): ('▼', (-1, 0)), (2, 2): ('↘', (-1, -1))}
        for (r_, c_), (txt, vec) in arrows.items():
            b = QPushButton(txt)
            b.setFixedSize(54, 40)
            b.setStyleSheet('font-size:16px;')
            if vec == (0, 0):
                b.clicked.connect(lambda: self.backend.send_cmd(0.0, 0.0))
            else:
                b.pressed.connect(lambda vv=vec: self.pad.add(vv))
                b.released.connect(lambda vv=vec: self.pad.discard(vv))
            pg.addWidget(b, r_, c_)
        padbox.setMinimumWidth(330)
        h.addWidget(padbox)
        opts = QGroupBox('SPEED && VIEW')
        og = QGridLayout(opts)
        self.speed = QSlider(Qt.Horizontal, minimum=10, maximum=100, value=50)
        self.speed_lbl = QLabel('50 %')
        self.speed.valueChanged.connect(lambda v_: self.speed_lbl.setText(f'{v_} %'))
        og.addWidget(QLabel('max speed'), 0, 0)
        og.addWidget(self.speed, 0, 1)
        og.addWidget(self.speed_lbl, 0, 2)
        self.steer = QSlider(Qt.Horizontal, minimum=20, maximum=100, value=100)
        og.addWidget(QLabel('max steer'), 1, 0)
        og.addWidget(self.steer, 1, 1)
        self.follow_cb = QCheckBox('follow robot (F)')
        self.follow_cb.setChecked(True)
        self.follow_cb.toggled.connect(self.map.set_follow)
        og.addWidget(self.follow_cb, 2, 0, 1, 2)
        b_fit = QPushButton('fit map')
        b_fit.clicked.connect(self.map.fit_map)
        b_clear = QPushButton('clear trail')
        b_clear.clicked.connect(self.backend.clear_trail)
        og.addWidget(b_fit, 3, 0)
        og.addWidget(b_clear, 3, 1)
        h.addWidget(opts, 1)
        info = QGroupBox('ROBOT')
        ig = QVBoxLayout(info)
        self.info_lbl = QLabel('')
        self.info_lbl.setTextFormat(Qt.RichText)
        self.info_lbl.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        ig.addWidget(self.info_lbl)
        h.addWidget(info, 1)
        tabs.addTab(drive, 'DRIVE')

        # ── Mapping & Navigation ──
        mapw = QWidget()
        mg = QGridLayout(mapw)
        launch = QGroupBox('LAUNCH')
        lg = QGridLayout(launch)
        self.sim_time = QCheckBox('use simulation time (Gazebo)')
        self.proc_btns = {}
        specs = [('Robot (real)', 'robot', 0, 0), ('Gazebo sim', 'sim', 0, 1),
                 ('Mock demo', 'mock', 0, 2), ('SLAM mapping', 'slam', 1, 0),
                 ('SLAM localization', 'loc', 1, 1), ('Nav2', 'nav', 1, 2), ('RViz', 'rviz', 2, 0)]
        for label, key, r_, c_ in specs:
            b = QPushButton(f'●  {label}')
            b.setCheckable(True)
            b.clicked.connect(lambda checked, k=key: self._toggle_proc(k, checked))
            lg.addWidget(b, r_, c_)
            self.proc_btns[key] = b
        stop_all = QPushButton('■  stop all')
        stop_all.clicked.connect(self.procs.stop_all)
        lg.addWidget(stop_all, 2, 2)
        lg.addWidget(self.sim_time, 2, 1)
        mg.addWidget(launch, 0, 0, 2, 1)
        save = QGroupBox('SAVE MAP  (occupancy .pgm/.yaml + SLAM pose-graph)')
        sg = QHBoxLayout(save)
        self.map_name = QLineEdit(os.path.expanduser('~/maps/my_room'))
        b_save = QPushButton('💾  save map')
        b_save.clicked.connect(lambda: self.backend.save_map(self.map_name.text()))
        sg.addWidget(self.map_name, 1)
        sg.addWidget(b_save)
        mg.addWidget(save, 0, 1)
        loc = QGroupBox('LOCALIZATION MAP  (pose-graph, no extension)')
        lo = QHBoxLayout(loc)
        self.loc_map = QLineEdit(os.path.expanduser('~/maps/my_room'))
        b_browse = QPushButton('browse…')
        b_browse.clicked.connect(self._browse_map)
        lo.addWidget(self.loc_map, 1)
        lo.addWidget(b_browse)
        mg.addWidget(loc, 1, 1)
        hint = QLabel('Mapping: start Robot (or Gazebo) → SLAM mapping → drive slowly around the room '
                      '→ save map.   Navigation: SLAM localization (or keep mapping) → Nav2 → '
                      'right-click-drag a goal on the map.')
        hint.setWordWrap(True)
        hint.setStyleSheet('color:#6f7f92;')
        mg.addWidget(hint, 2, 0, 1, 2)
        tabs.addTab(mapw, 'MAPPING && NAV')

        # ── Topics ──
        tw = QWidget()
        th = QHBoxLayout(tw)
        left = QVBoxLayout()
        self.topic_table = QTableWidget(0, 2)
        self.topic_table.setHorizontalHeaderLabels(['topic', 'type'])
        self.topic_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.topic_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.topic_table.verticalHeader().setVisible(False)
        self.topic_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.topic_table.itemSelectionChanged.connect(self._topic_selected)
        b_ref = QPushButton('↻  refresh topics')
        b_ref.clicked.connect(self._refresh_topics)
        left.addWidget(self.topic_table, 1)
        left.addWidget(b_ref)
        th.addLayout(left, 2)
        right = QVBoxLayout()
        self.echo_hdr = QLabel('select a topic to echo it live')
        self.echo_txt = QPlainTextEdit()
        self.echo_txt.setReadOnly(True)
        right.addWidget(self.echo_hdr)
        right.addWidget(self.echo_txt, 1)
        th.addLayout(right, 3)
        tabs.addTab(tw, 'TOPICS')

        # ── Log ──
        self.log_txt = QPlainTextEdit()
        self.log_txt.setReadOnly(True)
        self.log_txt.setMaximumBlockCount(3000)
        tabs.addTab(self.log_txt, 'LOG')
        tabs.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        return tabs

    # ─────────────────────────── periodic updates ───────────────────────────
    def _tick(self):
        s = self.backend.snapshot()
        for w in self.panels:
            w.set_snapshot(s)
        self.health.set_rates(s['rates'])
        if s['estop'] != self.estop_btn.isChecked():
            self.estop_btn.blockSignals(True)
            self.estop_btn.setChecked(s['estop'])
            self.estop_btn.setText('RELEASE' if s['estop'] else 'E-STOP')
            self.estop_btn.blockSignals(False)
        pose, o = s.get('pose'), s.get('odom') or {}
        msg = f'frame {s.get("frame")}'
        if pose:
            msg += f'   x {pose[0]:+.2f}  y {pose[1]:+.2f}  θ {math.degrees(pose[2]):+.0f}°'
        msg += f'   v {o.get("v", 0):+.2f} m/s   ω {o.get("w", 0):+.2f} rad/s'
        self.statusBar().showMessage(msg)

    def _slow_tick(self):
        s = self.backend.snapshot()
        b, i, sc = s.get('battery'), s.get('imu'), s.get('scan')
        closest = min(sc['ranges']) if sc and sc['ranges'] else None
        rows = [('mode', self.backend.name),
                ('battery', f'{b["v"]:.2f} V  ({b["pct"] * 100:.0f} %)' if b else '—'),
                ('closest obstacle', f'{closest:.2f} m' if closest else '—'),
                ('heading (IMU)', f'{i["yaw"]:+.1f}°' if i else '—'),
                ('accel', f'{i["ax"]:+.2f} {i["ay"]:+.2f} {i["az"]:+.2f} m/s²' if i else '—'),
                ('trail', f'{len(s["trail"])} pts')]
        self.info_lbl.setText('<table cellspacing=3>' + ''.join(
            f'<tr><td style="color:#6f7f92">{k}</td><td>&nbsp;{v}</td></tr>' for k, v in rows)
            + '</table>')
        if self.echo_topic:
            hz, txt = self.backend.echo()
            self.echo_hdr.setText(f'{self.echo_topic}   {hz:.1f} Hz')
            if txt != self.echo_txt.toPlainText():
                self.echo_txt.setPlainText(txt)

    echo_topic = None

    # ─────────────────────────── teleop ───────────────────────────
    def eventFilter(self, obj, ev):
        if ev.type() in (QEvent.KeyPress, QEvent.KeyRelease) and not ev.isAutoRepeat():
            if isinstance(QApplication.focusWidget(), (QLineEdit, QPlainTextEdit)):
                return False
            k = ev.key()
            keymap = {Qt.Key_W: 'f', Qt.Key_Up: 'f', Qt.Key_S: 'b', Qt.Key_Down: 'b',
                      Qt.Key_A: 'l', Qt.Key_Left: 'l', Qt.Key_D: 'r', Qt.Key_Right: 'r'}
            if k in keymap:
                (self.keys.add if ev.type() == QEvent.KeyPress else self.keys.discard)(keymap[k])
                return True
            if ev.type() == QEvent.KeyPress and k == Qt.Key_Space:
                self.estop_btn.setChecked(not self.estop_btn.isChecked())
                return True
            if ev.type() == QEvent.KeyPress and k == Qt.Key_F:
                self.follow_cb.setChecked(not self.follow_cb.isChecked())
                return True
        return False

    def _teleop_tick(self):
        fwd = ('f' in self.keys) - ('b' in self.keys) + sum(v[0] for v in self.pad)
        left = ('l' in self.keys) - ('r' in self.keys) + sum(v[1] for v in self.pad)
        fwd, left = max(-1, min(1, fwd)), max(-1, min(1, left))
        if fwd == 0 and left == 0:
            if self.teleop_was_active:
                self.backend.send_cmd(0.0, 0.0)
                self.teleop_was_active = False
            return
        self.teleop_was_active = True
        v = fwd * self.g['max_speed'] * self.speed.value() / 100.0
        delta = left * self.g['max_steer'] * self.steer.value() / 100.0
        w = v * math.tan(delta) / self.g['wheelbase'] if abs(v) > 1e-3 else 0.3 * left
        self.backend.send_cmd(v, w)

    def _estop(self, on):
        self.backend.set_estop(on)
        self.estop_btn.setText('RELEASE' if on else 'E-STOP')

    # ─────────────────────────── processes ───────────────────────────
    def _proc_argv(self, key):
        st = 'true' if self.sim_time.isChecked() else 'false'
        L = ['ros2', 'launch', 'ackermann_bot']
        return {'robot': L + ['robot.launch.py'],
                'sim': L + ['sim.launch.py', 'rviz:=false'],
                'mock': L + ['display.launch.py', 'rviz:=false', 'demo:=false'],
                'slam': L + ['slam.launch.py', f'use_sim_time:={st}'],
                'loc': L + ['slam.launch.py', 'mode:=localization',
                            f'map:={os.path.expanduser(self.loc_map.text())}', f'use_sim_time:={st}'],
                'nav': L + ['nav.launch.py', f'use_sim_time:={st}'],
                'rviz': L + ['monitor.launch.py']}[key]

    def _toggle_proc(self, key, checked):
        if key == 'sim' and checked:
            self.sim_time.setChecked(True)
        if checked:
            if key == 'loc' and self.procs.running('slam'):
                self.procs.stop('slam')
            if key == 'slam' and self.procs.running('loc'):
                self.procs.stop('loc')
            self.procs.start(key, self._proc_argv(key))
        else:
            self.procs.stop(key)

    def _refresh_proc_buttons(self):
        for key, b in self.proc_btns.items():
            on = self.procs.running(key)
            b.blockSignals(True)
            b.setChecked(on)
            b.blockSignals(False)

    def _browse_map(self):
        f, _ = QFileDialog.getOpenFileName(self, 'SLAM pose-graph', os.path.expanduser('~/maps'),
                                           'Pose graph (*.posegraph)')
        if f:
            self.loc_map.setText(f[:-len('.posegraph')] if f.endswith('.posegraph') else f)

    # ─────────────────────────── topics / log ───────────────────────────
    def _refresh_topics(self):
        try:
            rows = self.backend.topics()
        except Exception as e:
            self._append_log(f'topic list failed: {e}')
            return
        self.topic_table.setRowCount(len(rows))
        for i, (n, t) in enumerate(rows):
            self.topic_table.setItem(i, 0, QTableWidgetItem(n))
            self.topic_table.setItem(i, 1, QTableWidgetItem(t))

    def _topic_selected(self):
        items = self.topic_table.selectedItems()
        if not items:
            return
        row = items[0].row()
        topic = self.topic_table.item(row, 0).text()
        typ = self.topic_table.item(row, 1).text().split(',')[0].strip()
        try:
            self.backend.set_echo(topic, typ)
            self.echo_topic = topic
        except Exception as e:
            self._append_log(f'echo {topic} failed: {e}')

    def _append_log(self, text):
        self.log_txt.appendPlainText(f'{time.strftime("%H:%M:%S")}  {text}')

    def closeEvent(self, e):
        self.procs.stop_all()
        self.backend.stop()
        super().closeEvent(e)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Ackermann Bot Control Center')
    ap.add_argument('--demo', action='store_true', help='built-in simulator, no ROS required')
    args, _ = ap.parse_known_args(argv)
    demo = args.demo
    if not demo:
        try:
            from ackermann_bot.gui.ros_backend import RosBackend
            factory = RosBackend
        except ImportError as e:
            print(f'ROS 2 not available ({e}) → starting in --demo mode')
            demo = True
    if demo:
        from ackermann_bot.gui.demo_backend import DemoBackend
        factory = DemoBackend
    app = QApplication(sys.argv[:1])
    app.setStyleSheet(STYLE)
    win = ControlCenter(factory, demo)
    win.show()
    signal.signal(signal.SIGINT, lambda *_: win.close())
    keepalive = QTimer(timeout=lambda: None, interval=200)   # let Python handle Ctrl-C
    keepalive.start()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
