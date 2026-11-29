"""Main window of the RR100 Mode Launcher."""
import html
import os
import signal
import socket
import sys
import time

from PyQt5 import QtCore, QtWidgets

from . import base as basectl
from . import session
from .config import Config
from .modes import Runner
from .monitor import Monitor
from .page_check import CheckPage
from .page_library import LibraryPage
from .page_mapping import MappingPage
from .page_navigate import NavigatePage
from .page_offline import OfflinePage
from .procs import ProcessManager
from .widgets import STYLE, MetadataDialog, dot, muted, pill

MODE_NAMES = {'mapping': 'mapping', 'navigate': 'navigate', 'check': 'system check',
              'offline': 'bag replay'}
PAGE_OF_MODE = {'mapping': 1, 'navigate': 2, 'offline': 3, 'check': 4}


class HomePage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.setObjectName('page')
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(24, 20, 24, 20)
        h = QtWidgets.QLabel('What do you want to do?')
        h.setStyleSheet('font-size: 17pt; font-weight: 600;')
        lay.addWidget(h)
        lay.addWidget(muted('Each function starts only the layers it needs on top of '
                            'rr100.service, opens RViz, and closes everything it started when '
                            'it is done. One function runs at a time.'))
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(14)
        cards = [
            ('1 · Map a new area', 'slam_toolbox live mapping with optional rosbag recording. '
             'Saves .pgm, .yaml and .posegraph.', 1),
            ('2 · Navigate on a saved map', 'Pick a map, localize, click a point in RViz and '
             'the robot drives there.', 2),
            ('3 · Offline mapping from a bag', 'Replay a recorded bag through gmapping and save '
             'the map as a numbered run.', 3),
            ('4 · System check', 'Rates, TF links, clock and the EKF inputs and output, live.', 4),
            ('Maps & bags', 'Saved maps and recorded bags with their catalogue entries.', 5),
        ]
        for i, (title, text, page) in enumerate(cards):
            b = QtWidgets.QPushButton('%s\n\n%s' % (title, text))
            b.setProperty('role', 'card')
            b.clicked.connect(lambda _, p=page: win.nav.setCurrentRow(p))
            grid.addWidget(b, i // 2, i % 2)
        lay.addLayout(grid)
        lay.addSpacing(10)
        h = QtWidgets.QHBoxLayout()
        self.left_btn = QtWidgets.QPushButton('Check for leftovers from an earlier session')
        self.left_btn.clicked.connect(lambda: win.check_leftovers())
        h.addWidget(self.left_btn)
        h.addWidget(muted('Use this if a connection drop left launches running that this '
                          'window does not show.'), 1)
        lay.addLayout(h)
        lay.addStretch(1)
        self.win = win

    def refresh(self):
        self.left_btn.setEnabled(self.win.runner.mode is None and not self.win.runner.busy())


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        os.makedirs(cfg.session_log_dir, exist_ok=True)
        self.pm = ProcessManager(cfg.session_log_dir, cfg.state_file)
        self.pm.writable = False        # until check_leftovers() has run
        self.mon = Monitor(cfg, self)
        self.runner = Runner(cfg, self.pm, self.mon, self)
        self.svc_state = 'unknown'
        self._leave_running = False
        self._close_after_stop = False

        self.setWindowTitle('RR100 Mode Launcher')
        self.resize(1320, 860)
        central = QtWidgets.QWidget()
        central.setObjectName('central')
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # top bar
        top = QtWidgets.QFrame()
        top.setObjectName('topbar')
        top.setFixedHeight(54)
        th = QtWidgets.QHBoxLayout(top)
        th.setContentsMargins(18, 0, 18, 0)
        t = QtWidgets.QLabel('RR100 Mode Launcher')
        t.setObjectName('title')
        th.addWidget(t)
        s = QtWidgets.QLabel(socket.gethostname())
        s.setObjectName('subtitle')
        th.addWidget(s)
        th.addStretch(1)
        self.p_base, self.p_odom, self.p_tf, self.p_mode = pill(), pill(), pill(), pill()
        for p in (self.p_base, self.p_odom, self.p_tf, self.p_mode):
            th.addWidget(p)
        root.addWidget(top)

        # warning banner
        self.banner = QtWidgets.QFrame()
        self.banner.setObjectName('banner')
        bh = QtWidgets.QHBoxLayout(self.banner)
        bh.setContentsMargins(16, 8, 16, 8)
        self.banner_text = QtWidgets.QLabel()
        self.banner_text.setWordWrap(True)
        self.banner_text.setTextFormat(QtCore.Qt.RichText)
        bh.addWidget(self.banner_text, 1)
        self.btn_start_base = QtWidgets.QPushButton('Start base')
        self.btn_start_base.setProperty('role', 'primary')
        self.btn_restart_base = QtWidgets.QPushButton('Restart base…')
        bh.addWidget(self.btn_start_base)
        bh.addWidget(self.btn_restart_base)
        root.addWidget(self.banner)

        # body: nav | pages over log
        body = QtWidgets.QHBoxLayout()
        body.setSpacing(0)
        self.nav = QtWidgets.QListWidget()
        self.nav.setObjectName('nav')
        self.nav.setFixedWidth(200)
        for text in ('Home', 'Map a new area', 'Navigate', 'Offline mapping', 'System check',
                     'Maps & bags'):
            self.nav.addItem(text)
        body.addWidget(self.nav)
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(0)
        self.pages = QtWidgets.QStackedWidget()
        self.home = HomePage(self)
        self.mapping = MappingPage(self)
        self.navigate = NavigatePage(self)
        self.offline = OfflinePage(self)
        self.check = CheckPage(self)
        self.library = LibraryPage(self)
        self.page_list = [self.home, self.mapping, self.navigate, self.offline, self.check,
                          self.library]
        for p in self.page_list:
            self.pages.addWidget(p)
        right.addWidget(self.pages, 1)
        logbox = QtWidgets.QWidget()
        logbox.setObjectName('page')
        lv = QtWidgets.QVBoxLayout(logbox)
        lv.setContentsMargins(20, 0, 20, 12)
        hl = QtWidgets.QHBoxLayout()
        lab = QtWidgets.QLabel('Log')
        lab.setStyleSheet('font-weight: 600; color: #4A524E;')
        hl.addWidget(lab)
        path = QtWidgets.QLabel('full logs: %s' % cfg.session_log_dir)
        path.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        path.setStyleSheet('font-family: monospace; color: #4A524E;')
        hl.addWidget(path)
        hl.addStretch(1)
        lv.addLayout(hl)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setObjectName('log')
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setFixedHeight(120)
        lv.addWidget(self.log)
        right.addWidget(logbox)
        body.addLayout(right, 1)
        root.addLayout(body, 1)
        self.setCentralWidget(central)
        self.nav.currentRowChanged.connect(self._nav_changed)
        self.nav.setCurrentRow(0)

        # wiring
        self.mon.updated.connect(self._on_monitor)
        self.runner.changed.connect(self.refresh)
        self.runner.log.connect(self.log_line)
        self.runner.finished.connect(self._finished)
        self.runner.monitor_restart.connect(self.mon.restart)
        self.btn_start_base.clicked.connect(self.runner.start_base)
        self.btn_restart_base.clicked.connect(self._restart_base)
        self.svc_timer = QtCore.QTimer(self)
        self.svc_timer.timeout.connect(self._poll_service)
        self.svc_timer.start(3000)
        self._poll_service()

    def log_line(self, text):
        self.log.appendPlainText(text)

    def _nav_changed(self, row):
        if 0 <= row < self.pages.count():
            self.pages.setCurrentIndex(row)
            page = self.page_list[row]
            if self.runner.mode is None and hasattr(page, 'rescan'):
                page.rescan()
            self.refresh()

    def _poll_service(self):
        self.svc_state = basectl.service_state(self.cfg.base['service'])
        self.refresh()

    def _on_monitor(self):
        self.check.record()
        self.refresh()

    # ---- warnings ----
    def collect_warnings(self):
        """[(level, text)], level in error|warn|info."""
        out = []
        r, mon = self.runner, self.mon
        if r.mode == 'offline' or r.mode_state == 'restoring':
            out.append(('info', 'Bag replay in progress: %s is stopped on purpose and the robot '
                        'cannot drive. It is started again when the replay ends.'
                        % self.cfg.base['service']))
            return out
        bst, btxt = mon.base_state()
        if bst == 'down':
            out.append(('error', 'Base is not up: %s. (%s is %s)'
                        % (btxt, self.cfg.base['service'], self.svc_state)))
            return out
        if bst == 'slow':
            out.append(('warn', 'Base: %s' % btxt))
        if mon.status.get('sim_time'):
            out.append(('warn', 'use_sim_time is true on this ROS master, so live data will not '
                        'be processed correctly. It is normally false outside a bag replay.'))
        if r.mode and r.mode_state == 'running':
            for layer in r.layers:
                name, label = layer['name'], layer['label']
                if not self.pm.alive(name):
                    out.append(('error', '%s has exited. It is not restarted automatically. '
                                'Log: %s' % (label, self.pm.log_path(name))))
                    continue
                topic = layer.get('wait_topic')
                if topic and self.cfg.topic(topic)['continuous']:
                    st, txt = mon.topic_state(topic)
                    if st == 'down':
                        out.append(('error', '%s, %s is not publishing' % (txt, label)))
                    elif st == 'slow':
                        out.append(('warn', txt))
                tf = layer.get('wait_tf')
                if tf:
                    ok, txt = mon.tf_state(*tf)
                    if not ok:
                        out.append(('error', '%s (%s)' % (txt, label)))
            if r.bag_path and r.layer_status.get('rosbag') == 'recording' \
                    and not self.pm.alive('rosbag'):
                out.append(('error', 'rosbag record has stopped unexpectedly. Log: %s'
                            % self.pm.log_path('rosbag')))
        return out

    # ---- refresh ----
    def refresh(self):
        r, mon = self.runner, self.mon
        bst, _ = mon.base_state()
        self.p_base.setText('%s rr100.service %s' % (
            dot('ok' if self.svc_state == 'active' else 'down'), self.svc_state))
        ost, _ = mon.topic_state(self.cfg.base['required_topic'])
        hz = mon.topic_hz(self.cfg.base['required_topic'])
        self.p_odom.setText('%s odom %s' % (dot(ost), ('%.0f Hz' % hz) if hz and ost != 'down'
                                            else ost))
        tok, _ = mon.tf_state(*self.cfg.base['required_tf'])
        self.p_tf.setText('%s TF %s → %s' % (dot('ok' if tok else 'down'),
                                             *self.cfg.base['required_tf']))
        mode = MODE_NAMES.get(r.mode, 'idle')
        extra = '' if r.mode_state in ('idle', 'running') else ' (%s)' % r.mode_state
        self.p_mode.setText('mode: %s%s' % (mode, extra))

        warns = self.collect_warnings()
        if warns:
            levels = [l for l, _ in warns]
            bg, border = ('#FEE4E2', '#F97066') if 'error' in levels else \
                (('#FFFAEB', '#FEC84B') if 'warn' in levels else ('#E3F1EE', '#0F766E'))
            self.banner.setStyleSheet('QFrame#banner { background: %s; border-bottom: 1px solid '
                                      '%s; }' % (bg, border))
            label = {'error': 'Not up:', 'warn': 'Warning:', 'info': 'Note:'}
            self.banner_text.setText('<br>'.join('<b>%s</b> %s' % (label[l], html.escape(t))
                                                 for l, t in warns))
            self.banner.show()
        else:
            self.banner.hide()
        idle = r.mode is None and not r.busy()
        base_down = bst == 'down' and r.mode_state != 'restoring'
        self.btn_start_base.setVisible(base_down and idle and self.svc_state != 'active')
        self.btn_restart_base.setVisible(base_down and idle and self.svc_state == 'active')
        for p in self.page_list:
            p.refresh()

    # ---- runner results ----
    def _finished(self, action, ok, msg, extra):
        titles = {'mapping': 'Mapping', 'navigate': 'Navigation', 'check': 'System check'}
        if action == 'start' and not ok and msg and msg != 'Cancelled.':
            QtWidgets.QMessageBox.warning(self, '%s did not start' % titles.get(extra, 'Function'),
                                          msg)
        elif action == 'save' and not ok:
            self.mapping.saved_lbl.setText('Save failed, see log.')
            QtWidgets.QMessageBox.warning(self, 'Save failed',
                                          'The map was not saved completely. See the log.')
        elif action == 'base' and not ok:
            QtWidgets.QMessageBox.warning(self, 'Base', msg)
        elif action == 'offline':
            if ok:
                QtWidgets.QMessageBox.information(self, 'Replay finished', msg)
            elif msg not in ('Cancelled.', 'Stopped.'):
                QtWidgets.QMessageBox.warning(self, 'Replay failed', msg)
            self.offline.rescan()
            if self._close_after_stop:
                self.close()
        elif action == 'stop':
            info = extra or {}
            if msg:
                QtWidgets.QMessageBox.warning(self, 'Bag', msg)
            if info.get('bag'):
                dlg = MetadataDialog(info['bag'], self.runner.area, self.runner.map_saved,
                                     self.cfg.modes['mapping'].get('record_topics', []), self)
                if dlg.exec_() == QtWidgets.QDialog.Accepted:
                    self.log_line('Catalogued: %s' % dlg.write())
            if self._close_after_stop:
                self.close()
        self.refresh()

    def _restart_base(self):
        svc = self.cfg.base['service']
        r = QtWidgets.QMessageBox.question(
            self, 'Restart base', '%s is active but the base topics are missing.\n\n'
            'Restart %s now? Nothing from the launcher is running.' % (svc, svc))
        if r == QtWidgets.QMessageBox.Yes:
            self.runner.restart_base()

    # ---- leftovers of an earlier session (dropped connection) ----
    def check_leftovers(self, startup=False):
        """Find launcher processes this window does not own and offer to take
        them over or stop them. Returns False if the launcher should quit."""
        r = self.runner
        if r.mode or r.busy():
            return True
        workers = session.stray_workers()
        if workers:
            session.terminate(workers)
            self.log_line('Closed %d monitor process(es) of an earlier session.' % len(workers))
        mine = {p.pid for p in self.pm._procs.values()}
        procs = [p for p in session.find_leftovers(self.cfg) if p.pid not in mine]
        if not procs:
            self.pm.writable = True
            if not startup:
                QtWidgets.QMessageBox.information(self, 'Leftovers',
                                                  'Nothing from an earlier session is running.')
            return True
        meta = session.infer_meta(procs, session.read_state(self.cfg), self.cfg)
        mode = meta['mode']
        extra = ''
        if mode == 'offline':
            extra = ('\n\nThis is an interrupted bag replay. It cannot be continued; stopping it '
                     'also restores the robot (use_sim_time false, %s on). The replay\'s map '
                     'is not saved.' % self.cfg.base['service'])
        elif meta.get('bag'):
            extra = '\n\nA rosbag is still recording: %s' % os.path.basename(meta['bag'])
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.Warning)
        box.setWindowTitle('Session still running')
        box.setText('These launcher processes are still running, probably from a dropped '
                    'connection (looks like: %s):' % MODE_NAMES.get(mode, mode))
        box.setInformativeText(session.describe(procs) + extra)
        box.setStyleSheet('QLabel { font-family: monospace; }')
        take = None
        if mode != 'offline':
            take = box.addButton('Take over', QtWidgets.QMessageBox.AcceptRole)
        stop = box.addButton('Stop all' if mode != 'offline' else 'Stop and restore robot',
                             QtWidgets.QMessageBox.DestructiveRole)
        box.addButton('Quit launcher' if startup else 'Leave them running',
                      QtWidgets.QMessageBox.RejectRole)
        box.exec_()
        clicked = box.clickedButton()
        if clicked is take or clicked is stop:
            self.pm.writable = True
            self.runner.adopt(meta, procs)
            self.nav.setCurrentRow(PAGE_OF_MODE.get(self.runner.mode, 0))
            if clicked is stop:
                self.runner.bag_path = meta.get('bag')
                self.runner.stop()
            return True
        return not startup

    # ---- closing ----
    def closeEvent(self, ev):
        r = self.runner
        if r.mode and not self._leave_running:
            box = QtWidgets.QMessageBox(self)
            box.setWindowTitle('Still running')
            box.setText('A %s session is running. What should happen to it?'
                        % MODE_NAMES.get(r.mode, r.mode))
            stop = box.addButton('Stop everything', QtWidgets.QMessageBox.DestructiveRole)
            leave = None
            if r.mode != 'offline':
                leave = box.addButton('Leave it running', QtWidgets.QMessageBox.AcceptRole)
            box.addButton(QtWidgets.QMessageBox.Cancel)
            box.exec_()
            clicked = box.clickedButton()
            if clicked is stop:
                self._close_after_stop = True
                if r.mode == 'mapping':
                    self.mapping.request_stop()
                else:
                    r.stop()
                if not r.busy() and r.mode_state not in ('stopping', 'restoring'):
                    self._close_after_stop = False     # stop was cancelled in a dialog
                ev.ignore()
                return
            if leave is None or clicked is not leave:
                ev.ignore()
                return
        self.mon.shutdown()
        ev.accept()


def main():
    # Ctrl+C in the terminal closes the GUI; launches keep running (own
    # sessions) and can be taken over on the next start.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyleSheet(STYLE)
    try:
        cfg = Config()
    except Exception as e:
        QtWidgets.QMessageBox.critical(None, 'RR100 Mode Launcher',
                                       'Could not load config/launcher.yaml:\n%s\n\n'
                                       'Is ~/rr100_dk/devel/setup.bash sourced?' % e)
        return 1
    # one launcher at a time; an old window from a dropped connection is closed
    locked = session.acquire_lock(cfg.log_root)
    others = session.other_launchers()
    if others:
        when = ', '.join('pid %d (started %s)' % (p, time.strftime('%H:%M', time.localtime(t)))
                         for p, t in others)
        r = QtWidgets.QMessageBox.question(
            None, 'RR100 Mode Launcher',
            'Another launcher window is still running: %s.\n\nThis is usually the window '
            'of a dropped connection, which can no longer be reached.\n\nClose it and '
            'continue here? Its launches keep running and can be taken over next.' % when,
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
        if r != QtWidgets.QMessageBox.Yes:
            return 0
        session.terminate([p for p, _ in others])
    if not locked and not session.acquire_lock(cfg.log_root):
        QtWidgets.QMessageBox.critical(None, 'RR100 Mode Launcher',
                                       'Could not take the launcher lock. Run\n'
                                       '  rosrun rr100_navigation rr100_launcher.py --list')
        return 1
    win = MainWindow(cfg)
    win.show()
    app.processEvents()
    if not win.check_leftovers(startup=True):
        win.mon.shutdown()
        return 0
    return app.exec_()
