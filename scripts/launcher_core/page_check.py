"""4 · System check: rates, TF links, clock, and the EKF inputs/outputs."""
import collections
import math
import time

from PyQt5 import QtCore, QtWidgets

from .widgets import button, dot, muted

try:
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.figure import Figure
except Exception:          # plot is optional
    FigureCanvas = None

HISTORY_S = 60.0


def fmt(v, f='%.3f'):
    return '—' if v is None else f % v


class CheckPage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName('page')
        cfg = win.cfg
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(20, 8, 20, 12)
        outer.setSpacing(14)

        # ---- left: health ----
        left = QtWidgets.QVBoxLayout()
        box1 = QtWidgets.QGroupBox('Topics')
        v1 = QtWidgets.QVBoxLayout(box1)
        self.topics = [t for t in cfg.watched_topics()]
        self.ttable = QtWidgets.QTableWidget(len(self.topics), 5)
        self.ttable.setHorizontalHeaderLabels(['', 'Topic', 'Expected', 'Measured', 'Comes from'])
        self._table_setup(self.ttable)
        for r, t in enumerate(self.topics):
            c = cfg.topic(t)
            exp = ('~%g Hz' % c['expected_hz']) if c['expected_hz'] else \
                (('≥ %g Hz' % c['min_hz']) if c['min_hz'] else 'seen')
            for col, text in enumerate(('', t, exp, '—', c['source'])):
                self.ttable.setItem(r, col, QtWidgets.QTableWidgetItem(text))
        v1.addWidget(self.ttable)
        left.addWidget(box1, 3)

        box2 = QtWidgets.QGroupBox('TF links and clock')
        v2 = QtWidgets.QVBoxLayout(box2)
        self.tfs = cfg.watched_tf()
        self.tftable = QtWidgets.QTableWidget(len(self.tfs) + 2, 3)
        self.tftable.setHorizontalHeaderLabels(['', 'Check', 'Result'])
        self._table_setup(self.tftable)
        for r, (p, c) in enumerate(self.tfs):
            label = '%s → %s' % (p, c)
            for col, text in enumerate(('', label, '—')):
                self.tftable.setItem(r, col, QtWidgets.QTableWidgetItem(text))
        n = len(self.tfs)
        for col, text in enumerate(('', 'scan stamp vs clock', '—')):
            self.tftable.setItem(n, col, QtWidgets.QTableWidgetItem(text))
        for col, text in enumerate(('', 'use_sim_time', '—')):
            self.tftable.setItem(n + 1, col, QtWidgets.QTableWidgetItem(text))
        v2.addWidget(self.tftable)
        left.addWidget(box2, 3)

        box3 = QtWidgets.QGroupBox('Manual drive check')
        v3 = QtWidgets.QVBoxLayout(box3)
        v3.addWidget(muted('Starts only the EKF and the scan pipeline and opens RViz. Drive '
                           'with the joystick and check that /scan_filtered lines up with the '
                           'walls and /odom_filtered follows the robot.'))
        h = QtWidgets.QHBoxLayout()
        self.start_btn = button('Start EKF + scan + RViz', 'primary')
        self.stop_btn = button('Stop', 'danger')
        h.addWidget(self.start_btn)
        h.addWidget(self.stop_btn)
        v3.addLayout(h)
        left.addWidget(box3, 0)
        outer.addLayout(left, 5)

        # ---- right: EKF panel ----
        box4 = QtWidgets.QGroupBox('EKF inputs → output (live)')
        v4 = QtWidgets.QVBoxLayout(box4)
        grid = QtWidgets.QGridLayout()
        self.vals = {}
        rows = [
            ('IN  wheel odom', 'in_odom_vx', 'vx m/s', '%.3f'),
            ('', 'in_odom_wz', 'wz rad/s', '%.3f'),
            ('', 'in_odom_yaw_deg', 'heading °', '%.1f'),
            ('IN  IMU', 'in_imu_wz', 'wz rad/s', '%.3f'),
            ('OUT /odom_filtered', 'out_x', 'x m', '%.2f'),
            ('', 'out_y', 'y m', '%.2f'),
            ('', 'out_yaw_deg', 'heading °', '%.1f'),
            ('', 'out_vx', 'vx m/s', '%.3f'),
            ('', 'out_wz', 'wz rad/s', '%.3f'),
            ('', 'out_sd_x', 'σx m', '%.3g'),
            ('', 'out_sd_y', 'σy m', '%.3g'),
            ('', 'out_sd_yaw', 'σyaw rad', '%.3g'),
        ]
        for r, (group, key, unit, f) in enumerate(rows):
            g = QtWidgets.QLabel(group)
            g.setStyleSheet('font-weight: 600; color: #2F3733;')
            u = QtWidgets.QLabel(unit)
            u.setStyleSheet('color: #4A524E;')
            val = QtWidgets.QLabel('—')
            val.setStyleSheet('font-family: monospace;')
            val.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            grid.addWidget(g, r, 0)
            grid.addWidget(u, r, 1)
            grid.addWidget(val, r, 2)
            self.vals[key] = (val, f)
        v4.addLayout(grid)
        self.cov_note = muted('')
        v4.addWidget(self.cov_note)
        self.hist = collections.deque()
        self._last_draw = 0.0
        if FigureCanvas is not None:
            self.fig = Figure(figsize=(4, 3.6), tight_layout=True)
            self.ax_w = self.fig.add_subplot(211)
            self.ax_h = self.fig.add_subplot(212)
            self.canvas = FigureCanvas(self.fig)
            self.canvas.setMinimumHeight(260)
            v4.addWidget(self.canvas, 1)
        else:
            v4.addWidget(muted('matplotlib not available: no plot.'))
        outer.addWidget(box4, 4)

        self.start_btn.clicked.connect(win.runner.start_check)
        self.stop_btn.clicked.connect(lambda: win.runner.stop())

    @staticmethod
    def _table_setup(t):
        t.verticalHeader().setVisible(False)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        t.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        t.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        t.horizontalHeader().setStretchLastSection(True)

    def _set_dot(self, table, row, state):
        lbl = table.cellWidget(row, 0)
        if lbl is None:
            lbl = QtWidgets.QLabel()
            lbl.setTextFormat(QtCore.Qt.RichText)
            lbl.setAlignment(QtCore.Qt.AlignCenter)
            table.setCellWidget(row, 0, lbl)
        lbl.setText(dot(state))

    # ---- data ----
    def record(self):
        """Called on every monitor update (also when the page is hidden)."""
        e = self.win.mon.status.get('ekf') or {}
        now = time.monotonic()
        self.hist.append((now, e.get('in_odom_wz'), e.get('in_imu_wz'), e.get('out_wz'),
                          e.get('in_odom_yaw_deg'), e.get('out_yaw_deg')))
        while self.hist and now - self.hist[0][0] > HISTORY_S:
            self.hist.popleft()

    def refresh(self):
        w, mon, r = self.win, self.win.mon, self.win.runner
        mine = r.mode == 'check'
        self.start_btn.setEnabled(r.mode is None and not r.busy())
        self.stop_btn.setEnabled(mine and r.mode_state in ('starting', 'running'))
        if not self.isVisible():
            return
        # Only what should be running now is red when missing; the rest is grey.
        exp_topics = {w.cfg.base['required_topic']} | {
            t for t, c in w.cfg.topics.items() if c.get('source') == w.cfg.base['service']}
        exp_tf = {tuple(w.cfg.base['required_tf'])}
        for layer in r.layers:
            if layer.get('wait_topic'):
                exp_topics.add(layer['wait_topic'])
            if layer.get('wait_tf'):
                exp_tf.add(tuple(layer['wait_tf']))
                if layer['wait_tf'][0] == 'map':
                    exp_tf.add(('map', 'base_footprint'))
        for row, t in enumerate(self.topics):
            st, txt = mon.topic_state(t)
            hz = mon.topic_hz(t)
            if st == 'down' and t not in exp_topics:
                st, shown = 'unknown', 'not running'
            else:
                shown = 'not up' if st == 'down' else ('%.1f Hz' % hz if hz else st)
            self._set_dot(self.ttable, row, st)
            self.ttable.item(row, 3).setText(shown)
        for row, (p, c) in enumerate(self.tfs):
            ok, txt = mon.tf_state(p, c)
            state = 'ok' if ok else ('down' if (p, c) in exp_tf else 'unknown')
            self._set_dot(self.tftable, row, state)
            self.tftable.item(row, 2).setText('ok' if ok else (
                txt.replace('TF %s -> %s ' % (p, c), '') if state == 'down' else 'not running'))
        n = len(self.tfs)
        delay = mon.status.get('scan_delay')
        dstate = 'unknown' if delay is None else ('ok' if abs(delay) < 0.3 else 'down')
        self._set_dot(self.tftable, n, dstate)
        self.tftable.item(n, 2).setText('—' if delay is None else '%.2f s%s' % (
            delay, '' if dstate == 'ok' else '  (clock mismatch?)'))
        sim = mon.status.get('sim_time')
        sstate = 'unknown' if sim is None else ('down' if sim and r.mode != 'offline' else 'ok')
        self._set_dot(self.tftable, n + 1, sstate)
        self.tftable.item(n + 1, 2).setText('—' if sim is None else str(bool(sim)).lower())

        e = dict(mon.status.get('ekf') or {})
        for k in ('x', 'y', 'yaw'):
            v = e.get('out_var_%s' % k)
            e['out_sd_%s' % k] = math.sqrt(v) if v is not None and v >= 0 else None
        for key, (lbl, f) in self.vals.items():
            lbl.setText(fmt(e.get(key), f))
        big = [k for k in ('x', 'y') if (e.get('out_sd_%s' % k) or 0) > 100]
        self.cov_note.setText('Position uncertainty is very large (σ > 100 m on %s): the EKF '
                              'covariance is not bounded.' % '/'.join(big) if big else '')
        if FigureCanvas is not None and time.monotonic() - self._last_draw > 1.0:
            self._last_draw = time.monotonic()
            self._draw()

    def _draw(self):
        if not self.hist:
            return
        t0 = self.hist[-1][0]
        ts = [h[0] - t0 for h in self.hist]

        def series(i):
            return [h[i] if h[i] is not None else float('nan') for h in self.hist]
        self.ax_w.clear()
        self.ax_w.plot(ts, series(1), label='wheel', lw=1.2)
        self.ax_w.plot(ts, series(2), label='IMU', lw=1.2)
        self.ax_w.plot(ts, series(3), label='EKF', lw=1.6)
        self.ax_w.set_ylabel('yaw rate rad/s', fontsize=8)
        self.ax_w.legend(fontsize=7, loc='upper left')
        self.ax_w.tick_params(labelsize=7)
        self.ax_h.clear()
        self.ax_h.plot(ts, series(4), label='wheel odom', lw=1.2)
        self.ax_h.plot(ts, series(5), label='EKF', lw=1.6)
        self.ax_h.set_ylabel('heading °', fontsize=8)
        self.ax_h.set_xlabel('s', fontsize=8)
        self.ax_h.legend(fontsize=7, loc='upper left')
        self.ax_h.tick_params(labelsize=7)
        self.canvas.draw_idle()
