"""Start and stop the launcher's OWN processes (roslaunch, rosbag, rviz, ...).

Every process gets its own session / process group, so that
  * it keeps running if the SSH / X connection to the GUI drops, and
  * Stop can send SIGINT to the whole group (roslaunch and all its nodes),
    exactly like pressing Ctrl+C in a terminal.
Escalation (SIGTERM, then SIGKILL) only happens if a process ignores SIGINT
for the whole grace period. Processes that the launcher did not start (the
vendor rr100.service graph) are never signalled.

A small state file lists what is running, so a restarted launcher can take
over a session that survived a dropped connection.
"""
import json
import os
import signal
import subprocess
import threading
import time


def pid_alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    try:
        with open('/proc/%d/stat' % pid) as f:
            state = f.read().rsplit(')', 1)[1].split()[0]
        return state != 'Z'
    except (OSError, IndexError):
        return False


def group_alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def tail_file(path, n=15):
    try:
        with open(path, 'rb') as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 16000))
            lines = f.read().decode('utf-8', 'replace').splitlines()
        return '\n'.join(lines[-n:])
    except OSError:
        return '(no log)'


class Proc:
    def __init__(self, name, cmd, pid, log_path, started, popen=None):
        self.name, self.cmd, self.pid = name, cmd, pid
        self.log_path, self.started, self.popen = log_path, started, popen

    def alive(self):
        if self.popen is not None:
            return self.popen.poll() is None
        return pid_alive(self.pid)

    def returncode(self):
        return self.popen.poll() if self.popen is not None else None

    def to_json(self):
        return {'name': self.name, 'cmd': self.cmd, 'pid': self.pid,
                'log': self.log_path, 'started': self.started}


class ProcessManager:
    def __init__(self, log_dir, state_file):
        self.log_dir = log_dir
        self.state_file = state_file
        os.makedirs(log_dir, exist_ok=True)
        self._lock = threading.RLock()
        self._procs = {}       # name -> Proc, in start order
        self._logs = {}        # name -> last log path (kept after stop)
        self.meta = {}         # mode info saved with the state
        # False until the GUI has checked for leftovers of an earlier session,
        # so a new launcher never overwrites a state file that lists live processes.
        self.writable = True

    # ---- queries -------------------------------------------------------------
    def has(self, name):
        with self._lock:
            return name in self._procs

    def alive(self, name):
        with self._lock:
            p = self._procs.get(name)
        return p is not None and p.alive()

    def names(self):
        with self._lock:
            return list(self._procs)

    def log_path(self, name):
        return self._logs.get(name, '')

    def tail(self, name, n=15):
        return tail_file(self.log_path(name), n)

    # ---- start / stop --------------------------------------------------------
    def start(self, name, cmd):
        with self._lock:
            if name in self._procs and self._procs[name].alive():
                raise RuntimeError('%s is already running' % name)
            log_path = os.path.join(self.log_dir, name + '.log')
            with open(log_path, 'ab') as log:
                log.write(('\n=== %s  %s\n' % (time.strftime('%H:%M:%S'), ' '.join(cmd))).encode())
                log.flush()
                popen = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
            p = Proc(name, list(cmd), popen.pid, log_path, time.time(), popen)
            self._procs[name] = p
            self._logs[name] = log_path
            self._save()
            return p

    def stop(self, name, grace=15.0, log=None):
        """Ctrl+C the process group, wait `grace` s, escalate only if needed."""
        with self._lock:
            p = self._procs.get(name)
        if p is None:
            return True
        steps = ((signal.SIGINT, grace), (signal.SIGTERM, 5.0), (signal.SIGKILL, 3.0))
        for sig, wait in steps:
            if not self._running(p):
                break
            if sig != signal.SIGINT and log:
                log('%s did not stop after SIGINT, sending %s' % (name, sig.name))
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            self._wait_gone(p, wait)
        stopped = not self._running(p)
        with self._lock:
            self._procs.pop(name, None)
            self._save()
        return stopped

    def _running(self, p):
        if p.popen is not None:
            p.popen.poll()           # reap the leader so it is not a zombie
        return p.alive() or group_alive(p.pid)

    def _wait_gone(self, p, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if not self._running(p):
                return True
            time.sleep(0.2)
        return False

    # ---- state file ----------------------------------------------------------
    def set_meta(self, meta):
        with self._lock:
            self.meta = dict(meta or {})
            self._save()

    def _save(self):
        if not self.writable:
            return
        data = {'meta': self.meta, 'procs': [p.to_json() for p in self._procs.values()],
                'saved': time.time()}
        try:
            os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
            tmp = self.state_file + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(data, f, indent=1)
            os.replace(tmp, self.state_file)
        except OSError:
            pass

    def load_previous(self):
        """(meta, [Proc]) of a previous launcher session that is still running."""
        try:
            with open(self.state_file) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return {}, []
        procs = []
        for d in data.get('procs', []):
            p = Proc(d['name'], d['cmd'], d['pid'], d.get('log', ''), d.get('started', 0))
            if p.alive() and self._cmd_matches(p):
                procs.append(p)
        return data.get('meta', {}) or {}, procs

    @staticmethod
    def _cmd_matches(p):
        """Guard against a recycled PID belonging to some other program."""
        try:
            with open('/proc/%d/cmdline' % p.pid, 'rb') as f:
                cmdline = f.read().decode('utf-8', 'replace').replace('\0', ' ')
        except OSError:
            return False
        return bool(p.cmd) and os.path.basename(p.cmd[0]) in cmdline

    def adopt(self, procs, meta):
        with self._lock:
            for p in procs:
                self._procs[p.name] = p
                self._logs[p.name] = p.log_path
            self.meta = dict(meta or {})
            self._save()
