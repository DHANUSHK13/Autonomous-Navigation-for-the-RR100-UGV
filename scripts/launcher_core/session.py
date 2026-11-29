"""Recovery after a dropped connection (no Qt here, so the command line can use it).

* Single instance: every launcher holds an flock on <log_root>/launcher.lock.
  The kernel releases it when the process dies, so a stale lock is impossible.
* Leftover detection straight from /proc, independent of the state file:
  only processes of this user that are SESSION LEADERS (the launcher starts
  every process with its own session) and whose command line matches a
  launcher command. Nodes inside a launch, anything started from a terminal
  and the vendor rr100.service graph are never matched.
* `--stop-all` / `--list` command line for when no window can be opened.
* Quiet removal of dead /rr100_launcher_monitor_* and /rviz_* registrations
  from the ROS master (only nodes whose port refuses connections).
"""
import errno
import fcntl
import glob
import json
import os
import signal
import sys
import time
import xmlrpc.client

from . import base as basectl
from .procs import Proc, ProcessManager, pid_alive

LAUNCHER_SCRIPT = 'rr100_launcher.py'
WORKER_SCRIPT = 'monitor_worker.py'
# start order; stopping goes the other way round
START_ORDER = ['roscore', 'filter', 'static_tf', 'ekf', 'scan', 'slam_mapping',
               'slam_localization', 'navigation', 'algo', 'play', 'rosbag', 'rviz']
OFFLINE_NAMES = {'roscore', 'filter', 'static_tf', 'algo', 'play'}
_lock_fd = None


# ---- /proc helpers -------------------------------------------------------------
def _cmdline(pid):
    try:
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            return [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
    except OSError:
        return []


def _stat(pid):
    """(ppid, session) or None."""
    try:
        with open('/proc/%d/stat' % pid) as f:
            rest = f.read().rsplit(')', 1)[1].split()
        return int(rest[1]), int(rest[3])
    except (OSError, IndexError, ValueError):
        return None


def _my_pids():
    uid = os.getuid()
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                if os.stat('/proc/' + d).st_uid == uid:
                    yield int(d)
            except OSError:
                pass


def _start_time(pid):
    try:
        return os.stat('/proc/%d' % pid).st_mtime
    except OSError:
        return 0


def _has_script(args, script):
    return any(os.path.basename(a) == script for a in args[:3])


# ---- single instance -------------------------------------------------------------
def acquire_lock(log_root):
    """True if this process now holds the launcher lock."""
    global _lock_fd
    os.makedirs(log_root, exist_ok=True)
    fd = os.open(os.path.join(log_root, 'launcher.lock'), os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        os.close(fd)
        return False
    os.ftruncate(fd, 0)
    os.write(fd, json.dumps({'pid': os.getpid(), 'started': time.time(),
                             'display': os.environ.get('DISPLAY', '')}).encode())
    _lock_fd = fd
    return True


def other_launchers():
    """[(pid, started)] of other running launcher windows (with or without lock)."""
    me = os.getpid()
    out = []
    for pid in _my_pids():
        if pid != me and _has_script(_cmdline(pid), LAUNCHER_SCRIPT):
            out.append((pid, _start_time(pid)))
    return out


def stray_workers():
    """Monitor workers whose launcher window is not this process."""
    me = os.getpid()
    out = []
    for pid in _my_pids():
        st = _stat(pid)
        if st and st[0] != me and _has_script(_cmdline(pid), WORKER_SCRIPT):
            out.append(pid)
    return out


def terminate(pids, timeout=5.0):
    """SIGTERM, then SIGKILL after timeout. Only for launcher windows and
    monitor workers, which hold no data and have no nodes of their own
    besides the monitor."""
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout and any(pid_alive(p) for p in pids):
        time.sleep(0.2)
    for pid in pids:
        if pid_alive(pid):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# ---- leftovers -----------------------------------------------------------------
def _name_for(args, cfg):
    """Launcher process name for a command line, or None."""
    base = [os.path.basename(a) for a in args]
    if 'roslaunch' in base:
        rest = args[base.index('roslaunch') + 1:]
        if len(rest) < 2 or rest[0] != 'rr100_navigation':
            return None
        launch = rest[1]
        for name, d in cfg.layer_defs.items():
            if len(d['cmd']) > 2 and d['cmd'][0] == 'roslaunch' and d['cmd'][2] == launch:
                return name
        for a in cfg.modes.get('offline', {}).get('algorithms', {}).values():
            if len(a['cmd']) > 2 and a['cmd'][2] == launch:
                return 'algo'
        return 'launch_' + launch.replace('.launch', '')
    if 'rosbag' in base:
        sub = args[base.index('rosbag') + 1:base.index('rosbag') + 2]
        return {'record': 'rosbag', 'play': 'play', 'filter': 'filter'}.get(sub[0] if sub else '')
    if 'publish_bag_static_tf.py' in base:
        return 'static_tf'
    if 'roscore' in base[:3]:
        return 'roscore'
    if base and base[0] == 'rviz':
        return 'rviz'
    return None


def _latest_log(cfg, name):
    logs = glob.glob(os.path.join(cfg.log_root, '*', name + '.log'))
    return max(logs, key=os.path.getmtime) if logs else ''


def find_leftovers(cfg, exclude=()):
    """Launcher-started processes still running, as Proc objects in start order."""
    found = []
    for pid in _my_pids():
        if pid in exclude:
            continue
        st = _stat(pid)
        if not st or st[1] != pid:          # not a session leader -> not started by us
            continue
        args = _cmdline(pid)
        name = _name_for(args, cfg)
        if name:
            found.append(Proc(name, args, pid, _latest_log(cfg, name), _start_time(pid)))
    found.sort(key=lambda p: (START_ORDER.index(p.name) if p.name in START_ORDER
                              else len(START_ORDER), p.started))
    seen = {}
    for p in found:                          # two of a kind -> keep both, unique names
        n = seen.get(p.name, 0)
        seen[p.name] = n + 1
        if n:
            p.name = '%s_%d' % (p.name, n + 1)
    return found


def _arg_after(args, flag):
    return args[args.index(flag) + 1] if flag in args and args.index(flag) + 1 < len(args) else None


def infer_meta(procs, state_meta, cfg):
    """Rebuild the session description (mode, map, bag, ...) from the
    processes, using the old state file where it agrees."""
    names = {p.name.split('_')[0] if p.name.startswith(('rosbag_', 'rviz_')) else p.name
             for p in procs}
    by = {p.name: p for p in procs}
    if names & OFFLINE_NAMES:
        mode = 'offline'
    elif 'slam_mapping' in names:
        mode = 'mapping'
    elif names & {'navigation', 'slam_localization'}:
        mode = 'navigate'
    else:
        mode = 'check'
    meta = dict(state_meta or {}) if (state_meta or {}).get('mode') == mode else {}
    meta['mode'] = mode
    meta['layers'] = [p.name for p in procs if p.name in cfg.layer_defs]
    fmt = dict(meta.get('fmt') or {})
    for n in ('slam_localization', 'navigation'):
        for a in (by[n].cmd if n in by else []):
            if a.startswith('map:='):
                fmt['map'] = a[5:]
    meta['fmt'] = fmt
    if 'rosbag' in by:
        stem = _arg_after(by['rosbag'].cmd, '-O')
        if stem:
            meta['bag'] = stem if stem.endswith('.bag') else stem + '.bag'
    if mode == 'offline':
        off = dict(meta.get('offline') or {})
        off.setdefault('phases', {})
        off.setdefault('roscore', 'roscore' in by)
        off['base_stopped'] = off.get('base_stopped') or \
            basectl.service_state(cfg.base['service']) != 'active'
        if 'play' in by:
            bags = [a for a in by['play'].cmd if a.endswith('.bag')]
            off.setdefault('input', bags[0] if bags else None)
        meta['offline'] = off
    return meta


def read_state(cfg):
    try:
        with open(cfg.state_file) as f:
            return json.load(f).get('meta') or {}
    except (OSError, ValueError):
        return {}


def describe(procs):
    def short(cmd):
        args = [a for a in cmd if not os.path.basename(a).startswith('python')]
        return ' '.join([os.path.basename(args[0])] + args[1:4])[:70] if args else ''
    return '\n'.join('  %-18s pid %-7d %s' % (p.name, p.pid, short(p.cmd)) for p in procs)


# ---- stale master registrations ----------------------------------------------------
class _Transport(xmlrpc.client.Transport):
    def __init__(self, timeout):
        super().__init__()
        self._timeout = timeout

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = self._timeout
        return conn


def _node_dead(uri):
    """True only if the node's port refuses / the host is gone. A slow node
    (timeout) counts as alive, so nothing alive is ever removed."""
    try:
        xmlrpc.client.ServerProxy(uri, transport=_Transport(3.0)).getPid('/rr100_launcher')
        return False
    except ConnectionRefusedError:
        return True
    except OSError as e:
        return e.errno in (errno.ECONNREFUSED, errno.EHOSTUNREACH, errno.ENETUNREACH)
    except Exception:
        return False


def cleanup_stale_nodes(prefixes=('/rr100_launcher_monitor_', '/rviz_'), skip=()):
    """Unregister dead launcher monitors / RViz windows from the master.
    Returns the names removed. Never touches other nodes."""
    try:
        import rosgraph
        master = rosgraph.Master('/rr100_launcher_cleanup')
        pubs, subs, srvs = master.getSystemState()
    except Exception:
        return []
    nodes = set()
    for group in (pubs, subs, srvs):
        for _, members in group:
            nodes.update(m for m in members if m.startswith(prefixes) and m not in skip)
    removed = []
    for node in sorted(nodes):
        try:
            uri = master.lookupNode(node)
        except Exception:
            continue
        if not _node_dead(uri):
            continue
        m = rosgraph.Master(node)
        for topic, members in pubs:
            if node in members:
                m.unregisterPublisher(topic, uri)
        for topic, members in subs:
            if node in members:
                m.unregisterSubscriber(topic, uri)
        for srv, members in srvs:
            if node in members:
                try:
                    m.unregisterService(srv, master.lookupService(srv))
                except Exception:
                    pass
        removed.append(node)
    return removed


# ---- command line ----------------------------------------------------------------------
def _stop_procs(procs, cfg, log):
    pm = ProcessManager(os.path.join(cfg.log_root, 'stop_all_' + time.strftime('%H%M%S')),
                        os.path.join(cfg.log_root, 'stop_all_state.json'))
    pm.adopt(procs, {})
    first = [('rosbag', 60), ('play', 10), ('filter', 10), ('rviz', 5)]
    for name, grace in first:
        for n in [x for x in pm.names() if x == name or x.startswith(name + '_')]:
            log('stopping %s%s' % (n, ' (closing the bag file)' if name == 'rosbag' else ''))
            pm.stop(n, grace=grace, log=log)
    ok = True
    for n in reversed(pm.names()):
        log('stopping %s' % n)
        if not pm.stop(n, grace=20, log=log):
            ok = False
            log('  %s is still running!' % n)
    return ok


def cli(argv):
    """rr100_launcher.py --list | --stop-all [--yes]"""
    from .config import Config
    stop = '--stop-all' in argv
    yes = '--yes' in argv or '-y' in argv
    cfg = Config()
    guis = other_launchers()
    workers = stray_workers()
    procs = find_leftovers(cfg)
    meta = infer_meta(procs, read_state(cfg), cfg) if procs else {}
    print('Launcher windows : %s' % (', '.join('pid %d' % p for p, _ in guis) or 'none'))
    print('Monitor workers  : %s' % (', '.join('pid %d' % p for p in workers) or 'none'))
    if procs:
        print('Launcher processes (mode: %s):\n%s' % (meta.get('mode'), describe(procs)))
    else:
        print('Launcher processes: none')
    if not stop:
        return 0
    if not (guis or workers or procs):
        removed = cleanup_stale_nodes()
        if removed:
            print('Removed stale registrations: %s' % ', '.join(removed))
        print('Nothing to stop.')
        return 0
    if not yes:
        if not sys.stdin.isatty():
            print('Add --yes to stop without asking.')
            return 1
        if input('Stop all of these? rr100.service is not touched. [y/N] ').strip().lower() != 'y':
            return 1
    if guis:
        print('closing old launcher window(s)')
        terminate([p for p, _ in guis])
    if workers:
        terminate(workers)
    ok = _stop_procs(procs, cfg, print) if procs else True
    if meta.get('mode') == 'offline':
        off = meta.get('offline') or {}
        import subprocess
        if not off.get('roscore'):
            try:
                r = subprocess.run(['rosparam', 'set', 'use_sim_time', 'false'],
                                   capture_output=True, timeout=10)
                print('use_sim_time set back to false' if r.returncode == 0 else
                      'could not set use_sim_time (no ROS master?)')
            except (OSError, subprocess.TimeoutExpired) as e:
                print('could not set use_sim_time: %s' % e)
        svc = cfg.base['service']
        if basectl.service_state(svc) != 'active':
            print('starting %s again (it was stopped for the bag replay)' % svc)
            okb, msg = basectl.sudo_systemctl('start', svc)
            print('  ok, check the base before driving' if okb else '  failed: %s' % msg)
    time.sleep(1.0)
    removed = cleanup_stale_nodes()
    if removed:
        print('Removed stale registrations: %s' % ', '.join(removed))
    print('Done.' if ok else 'Some processes did not stop, see above.')
    return 0 if ok else 1
