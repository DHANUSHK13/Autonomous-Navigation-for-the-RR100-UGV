"""GUI-side view of the system health.

Watches whether a ROS master is running, (re)starts monitor_worker.py for each
new master, and turns the worker's numbers into ok / slow / down verdicts with
plain-language messages.
"""
import json
import os
import sys
import time

from PyQt5 import QtCore

try:
    import rosgraph
except ImportError:          # GUI still opens; everything reads as "master offline"
    rosgraph = None

WORKER = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'monitor_worker.py')
WORKER_SILENT_AFTER = 3.0    # s without a status line -> readings are unknown


def master_run_id():
    """run_id of the running master, or None if no master is reachable."""
    if rosgraph is None:
        return None
    try:
        if not rosgraph.is_master_online():
            return None
        return rosgraph.Master('/rr100_launcher_gui').getParam('/run_id')
    except Exception:
        return None


class Monitor(QtCore.QObject):
    updated = QtCore.pyqtSignal()

    def __init__(self, cfg, parent=None):
        super().__init__(parent)
        self.cfg = cfg
        self.status = {'master': False, 'topics': {}, 'tf': {}, 'ekf': {}, 'scan_delay': None}
        self._last_line = 0.0
        self._run_id = None
        self._buf = b''
        self._proc = None
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._check_master)
        self._timer.start(1000)
        QtCore.QTimer.singleShot(0, self._check_master)

    # ---- worker lifecycle ----------------------------------------------------
    def _check_master(self):
        run_id = master_run_id()
        if run_id is None:
            if self._run_id is not None or self.status.get('master'):
                self._stop_worker()
                self._run_id = None
                self.status = dict(self.status, master=False, topics={}, tf={}, ekf={})
            self.updated.emit()
            return
        worker_dead = self._proc is None or self._proc.state() == QtCore.QProcess.NotRunning
        if run_id != self._run_id or worker_dead:
            self._run_id = run_id
            self._start_worker()
        self.status['master'] = True
        if time.time() - self._last_line > WORKER_SILENT_AFTER:
            self.updated.emit()

    def restart(self):
        """Fresh worker, e.g. after use_sim_time was changed."""
        self._stop_worker()
        self._run_id = None
        self._check_master()

    def _start_worker(self):
        self._stop_worker()
        topics = ','.join(self.cfg.watched_topics())
        tf = ','.join('%s>%s' % p for p in self.cfg.watched_tf())
        p = QtCore.QProcess(self)
        p.setProcessChannelMode(QtCore.QProcess.SeparateChannels)
        p.setStandardErrorFile(os.path.join(self.cfg.session_log_dir, 'monitor_worker.log'),
                               QtCore.QIODevice.Append)
        p.readyReadStandardOutput.connect(self._read)
        p.start(sys.executable, [WORKER, '--topics', topics, '--tf', tf])
        self._proc = p
        self._buf = b''

    def _stop_worker(self):
        if self._proc is not None:
            try:
                self._proc.readyReadStandardOutput.disconnect()
            except TypeError:
                pass
            self._proc.terminate()
            if not self._proc.waitForFinished(4000):
                self._proc.kill()
                self._proc.waitForFinished(1000)
            self._proc = None

    def shutdown(self):
        self._timer.stop()
        self._stop_worker()

    def _read(self):
        self._buf += bytes(self._proc.readAllStandardOutput())
        *lines, self._buf = self._buf.split(b'\n')
        for line in lines:
            try:
                d = json.loads(line.decode())
            except ValueError:
                continue
            d['master'] = True
            self.status = d
            self._last_line = time.time()
        if lines:
            self.updated.emit()

    # ---- verdicts ------------------------------------------------------------
    def readings_valid(self):
        return self.status.get('master') and time.time() - self._last_line < WORKER_SILENT_AFTER

    def topic_state(self, topic):
        """('ok'|'slow'|'down'|'unknown', text)."""
        if not self.status.get('master'):
            return 'unknown', 'ROS master offline'
        if not self.readings_valid():
            return 'unknown', 'waiting for monitor'
        c = self.cfg.topic(topic)
        t = self.status.get('topics', {}).get(topic)
        if not t or t.get('age') is None:
            return 'down', '%s is not up (no messages)' % topic
        age = t['age'] + (time.time() - self._last_line)
        if age > c['stale']:
            return 'down', '%s is not up (last message %.0f s ago)' % (topic, age)
        if c['min_hz'] and t['hz'] < c['min_hz']:
            exp = (', expected ~%g Hz' % c['expected_hz']) if c['expected_hz'] else ''
            return 'slow', '%s at %.1f Hz%s' % (topic, t['hz'], exp)
        return 'ok', ('%.1f Hz' % t['hz']) if t['hz'] else 'up'

    def topic_hz(self, topic):
        t = self.status.get('topics', {}).get(topic) or {}
        return t.get('hz')

    def tf_state(self, parent, child):
        """(ok: bool, text)."""
        if not self.readings_valid():
            return False, 'waiting for monitor'
        e = self.cfg.tf_entry(parent, child)
        t = self.status.get('tf', {}).get('%s>%s' % (parent, child))
        if not t or not t.get('ok'):
            return False, 'TF %s -> %s is not available' % (parent, child)
        if not e.get('static') and t.get('age') is not None and t['age'] > e.get('stale', 2.0):
            return False, 'TF %s -> %s is stale (%.1f s old)' % (parent, child, t['age'])
        return True, 'ok'

    def base_state(self):
        """('ok'|'slow'|'down'|'unknown', text) for the vendor base layer."""
        if not self.status.get('master'):
            return 'down', 'no ROS master (rr100.service is probably not running)'
        if not self.readings_valid():
            return 'unknown', 'waiting for monitor'
        topic = self.cfg.base['required_topic']
        st, txt = self.topic_state(topic)
        if st == 'down':
            return 'down', txt
        ok, ttxt = self.tf_state(*self.cfg.base['required_tf'])
        if not ok:
            return 'down', ttxt
        return st, txt
