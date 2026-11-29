"""Runs the step sequences of each function in a background thread.

Every step has a check (topic rate, TF link, log line). If a check fails the
sequence stops, cleans up what it started and reports why. Nothing is retried
or "repaired" automatically; the only automatic actions on the vendor side are
starting an offline base and, for a bag replay, stopping rr100.service and
starting it again afterwards.
"""
import os
import re
import shutil
import subprocess
import threading
import time

from PyQt5 import QtCore

from . import base as basectl
from .monitor import master_run_id

GOAL_STATUS = {0: 'pending', 1: 'driving', 2: 'cancelled', 3: 'REACHED', 4: 'ABORTED',
               5: 'rejected', 6: 'cancelling', 7: 'recalling', 8: 'recalled', 9: 'lost'}

OFFLINE_PHASES = [
    ('prepare', 'Prepare the input bag'),
    ('stop_base', 'Stop rr100.service'),
    ('master', 'ROS master for the replay'),
    ('sim_time', 'Set use_sim_time true'),
    ('static_tf', 'Publish the bag\'s static TF as one message'),
    ('algo', 'Start the mapping algorithm'),
    ('play', 'Play the bag'),
    ('save', 'Save the map'),
    ('restore', 'Restore: sim time off, rr100.service on'),
]


class Cancelled(Exception):
    pass


class StepFailed(Exception):
    pass


def free_gb(path):
    try:
        os.makedirs(path, exist_ok=True)
        return shutil.disk_usage(path).free / 1e9
    except OSError:
        return None


def run_quiet(cmd, timeout=15):
    """Run a short command; returns (returncode or None, output)."""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except subprocess.TimeoutExpired:
        return None, 'timeout'
    except OSError as e:
        return -1, str(e)


class Runner(QtCore.QObject):
    log = QtCore.pyqtSignal(str)
    changed = QtCore.pyqtSignal()
    finished = QtCore.pyqtSignal(str, bool, str, object)  # action, ok, message, extra
    monitor_restart = QtCore.pyqtSignal()                 # ask the GUI to restart the monitor

    def __init__(self, cfg, pm, monitor, parent=None):
        super().__init__(parent)
        self.cfg, self.pm, self.mon = cfg, pm, monitor
        self.mode = None            # mapping | navigate | check | offline | None
        self.mode_state = 'idle'    # idle | starting | running | stopping | restoring
        self.layers = []            # layer dicts started, in start order
        self.layer_status = {}      # name -> text
        self.area = None            # mapping: area name
        self.bag_path = None        # mapping: .bag being recorded
        self.map_saved = None       # mapping: last saved map name
        self.nav_map = None         # navigate: map in use
        self.offline = {}           # offline: bag, algo, run, input, phases, progress …
        self._cancel = threading.Event()
        self._thread = None
        self._aux = None

    # ---- helpers -------------------------------------------------------------
    def _log(self, msg):
        self.log.emit('[%s] %s' % (time.strftime('%H:%M:%S'), msg))

    def busy(self):
        return any(t is not None and t.is_alive() for t in (self._thread, self._aux))

    def _spawn(self, fn, *args, aux=False):
        t = threading.Thread(target=fn, args=args, daemon=True)
        if aux:
            self._aux = t
        else:
            self._thread = t
        t.start()

    def _set_layer(self, name, text):
        self.layer_status[name] = text
        self.changed.emit()

    def _save_meta(self):
        self.pm.set_meta({'mode': self.mode, 'area': self.area, 'bag': self.bag_path,
                          'layers': [l['name'] for l in self.layers],
                          'fmt': {'map': self.nav_map} if self.nav_map else {},
                          'map_saved': self.map_saved, 'offline': self.offline})

    def _sleep(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            if self._cancel.is_set():
                raise Cancelled()
            time.sleep(0.1)

    def _wait(self, desc, check, timeout, proc=None):
        t0 = time.monotonic()
        why = ''
        while time.monotonic() - t0 < timeout:
            if self._cancel.is_set():
                raise Cancelled()
            if proc and not self.pm.alive(proc):
                raise StepFailed('%s exited during start-up. Last log lines:\n%s'
                                 % (proc, self.pm.tail(proc)))
            ok, why = check()
            if ok:
                return
            time.sleep(0.25)
        raise StepFailed('%s not ready after %d s: %s' % (desc, timeout, why))

    def _layer_check(self, layer):
        def check():
            topic = layer.get('wait_topic')
            if topic:
                st, txt = self.mon.topic_state(topic)
                if st not in ('ok', 'slow'):
                    return False, txt
            tf = layer.get('wait_tf')
            if tf:
                ok, txt = self.mon.tf_state(*tf)
                if not ok:
                    return False, txt
            return True, ''
        return check

    def _begin(self, mode, **attrs):
        self._cancel.clear()
        self.mode, self.mode_state = mode, 'starting'
        self.layers, self.layer_status = [], {}
        self.area = self.bag_path = self.map_saved = self.nav_map = None
        self.offline = {}
        for k, v in attrs.items():
            setattr(self, k, v)
        self._save_meta()
        self.changed.emit()

    # ---- base ----------------------------------------------------------------
    def _base_ready(self):
        st, txt = self.mon.base_state()
        return st in ('ok', 'slow'), txt

    def _ensure_base(self):
        ok, why = self._base_ready()
        if ok:
            return
        svc = self.cfg.base['service']
        timeout = float(self.cfg.base.get('start_timeout', 45))
        state = basectl.service_state(svc)
        if state in ('active', 'activating', 'reloading'):
            self._log('%s is %s but the base is not up yet (%s). Waiting up to %d s…'
                      % (svc, state, why, timeout))
            try:
                self._wait('Base', self._base_ready, timeout)
                return
            except StepFailed:
                raise StepFailed('%s is running but the base topics are missing (%s). '
                                 'It is not restarted automatically: check it, or use '
                                 '"Restart base" when nothing else is running.' % (svc, why))
        attempts = int(self.cfg.base.get('max_start_attempts', 2))
        for n in range(1, attempts + 1):
            self._log('Base is offline (%s). Starting %s (attempt %d of %d)…'
                      % (state, svc, n, attempts))
            ok, msg = basectl.sudo_systemctl('start', svc)
            if not ok:
                raise StepFailed('Could not start %s: %s' % (svc, msg))
            try:
                self._wait('Base', self._base_ready, timeout)
                self._log('Base is up.')
                return
            except StepFailed as e:
                self._log(str(e))
        raise StepFailed('Base did not come up after %d attempts. Not trying further.' % attempts)

    def start_base(self):
        if self.busy() or self.mode:
            return
        self._cancel.clear()

        def run():
            try:
                self._ensure_base()
                self.finished.emit('base', True, 'Base is up.', None)
            except (StepFailed, Cancelled) as e:
                self._log(str(e))
                self.finished.emit('base', False, str(e), None)
        self._spawn(run)

    def restart_base(self):
        """Only on explicit user request and only when nothing is running."""
        if self.busy() or self.mode:
            return
        self._cancel.clear()

        def run():
            svc = self.cfg.base['service']
            self._log('Restarting %s (requested by you)…' % svc)
            ok, msg = basectl.sudo_systemctl('restart', svc)
            if not ok:
                self._log('Restart failed: %s' % msg)
                self.finished.emit('base', False, msg, None)
                return
            try:
                self._wait('Base', self._base_ready, float(self.cfg.base.get('start_timeout', 45)))
                self._log('Base is up.')
                self.finished.emit('base', True, 'Base is up.', None)
            except StepFailed as e:
                self._log(str(e))
                self.finished.emit('base', False, str(e), None)
        self._spawn(run)

    # ---- layered functions (mapping, navigate, check) ------------------------
    def start_mapping(self, area, bag_path):
        if self.busy() or self.mode:
            return
        self._begin('mapping', area=area, bag_path=bag_path)
        self._spawn(self._run_layered, 'mapping', {})

    def start_navigate(self, map_name):
        if self.busy() or self.mode:
            return
        self._begin('navigate', nav_map=map_name)
        self._spawn(self._run_layered, 'navigate', {'map': map_name})

    def start_check(self):
        if self.busy() or self.mode:
            return
        self._begin('check')
        self._spawn(self._run_layered, 'check', {})

    def _run_layered(self, mode, fmt):
        mcfg = self.cfg.modes[mode]
        layers = self.cfg.mode_layers(mode, fmt)
        try:
            self._log('%s: checking the base…' % mcfg.get('title', mode))
            self._ensure_base()
            self._check_conflicts(layers)
            for layer in layers:
                name, label = layer['name'], layer['label']
                self._set_layer(name, 'starting')
                for param in layer.get('clear_params', []):
                    self._clear_param(param)
                self._log('Starting %s' % label)
                self.pm.start(name, layer['cmd'])
                self.layers.append(layer)
                self._save_meta()
                self._wait(label, self._layer_check(layer), float(layer.get('timeout', 30)),
                           proc=name)
                self._set_layer(name, 'up')
                self._log('%s is up.' % label)
            if mode == 'mapping' and self.bag_path:
                self._start_record(mcfg)
            self._start_rviz(mcfg.get('rviz'))
            self.mode_state = 'running'
            self.changed.emit()
            if mode == 'mapping':
                self._log('Mapping is running. Drive slowly with the joystick; '
                          'return to the start to close the loop.')
            elif mode == 'navigate':
                self._log('Navigation is running on map "%s". In RViz: 2D Pose Estimate '
                          'first, then Publish Point to send a goal.' % self.nav_map)
            else:
                self._log('System check is running.')
            self.finished.emit('start', True, '', mode)
        except Cancelled:
            self._log('Start cancelled, cleaning up.')
            self._teardown()
            self.finished.emit('start', False, 'Cancelled.', mode)
        except (StepFailed, RuntimeError, OSError) as e:
            self._log('FAILED: %s' % e)
            self._log('Cleaning up what was started…')
            self._teardown()
            self.finished.emit('start', False, str(e), mode)

    def _check_conflicts(self, layers):
        """Refuse to start if something outside the launcher already provides
        what a layer is about to provide. Nothing is stopped automatically."""
        found = []
        for layer in layers:
            topic = layer.get('wait_topic')
            if topic and self.mon.topic_state(topic)[0] in ('ok', 'slow'):
                found.append('%s is already being published' % topic)
            tf = layer.get('wait_tf')
            if tf and tf[0] == 'map' and self.mon.tf_state(*tf)[0]:
                found.append('TF %s -> %s is already being published (another SLAM, '
                             'localization or gmapping is running)' % tuple(tf))
        if found:
            from .session import find_leftovers
            mine = {p.pid for p in self.pm._procs.values()}
            left = [p for p in find_leftovers(self.cfg) if p.pid not in mine]
            if left:
                raise StepFailed('Processes from an earlier launcher session are still running '
                                 '(%s).\n\nUse "Check for leftovers" on the Home page to take '
                                 'them over or stop them.' % ', '.join(p.name for p in left))
            raise StepFailed('Something is already running outside the launcher:\n  - %s\n\n'
                             'Stop it in its own terminal first (or wait a few seconds if '
                             'you just stopped it), then start again.' % '\n  - '.join(found))

    def _clear_param(self, param):
        rc, _ = run_quiet(['rosparam', 'delete', param], 10)
        if rc == 0:
            self._log('Cleared leftover parameters under %s' % param)

    def _start_record(self, mcfg):
        stem = self.bag_path[:-4] if self.bag_path.endswith('.bag') else self.bag_path
        os.makedirs(os.path.dirname(self.bag_path), exist_ok=True)
        cmd = ['rosbag', 'record', '-O', stem] + list(mcfg.get('record_topics', []))
        self._set_layer('rosbag', 'starting')
        self._log('Recording %s' % os.path.basename(self.bag_path))
        self.pm.start('rosbag', cmd)
        self._wait('rosbag record', lambda: (os.path.exists(self.bag_path + '.active'),
                                             'bag file not created yet'), 15, proc='rosbag')
        self._set_layer('rosbag', 'recording')

    def _start_rviz(self, rviz_file):
        cmd = ['rviz']
        if rviz_file:
            path = os.path.join(self.cfg.rviz_dir, rviz_file)
            if os.path.isfile(path):
                cmd += ['-d', path]
            else:
                self._log('RViz config %s not found, opening RViz with its default view.' % path)
        try:
            self.pm.start('rviz', cmd)
            self._set_layer('rviz', 'open')
        except (RuntimeError, OSError) as e:
            self._log('RViz could not be opened (%s). Continuing without it.' % e)

    def reopen_rviz(self):
        if self.mode and self.mode_state == 'running' and not self.pm.alive('rviz'):
            if self.pm.has('rviz'):
                self.pm.stop('rviz', grace=2)
            self._start_rviz(self.cfg.modes.get(self.mode, {}).get('rviz'))

    # ---- mapping: save map ---------------------------------------------------
    def save_map(self, name, then_stop=False):
        if self.mode != 'mapping' or self.mode_state != 'running' or self.busy():
            return
        self._spawn(self._run_save, name, then_stop, aux=True)

    def _run_cmd(self, cmd, timeout, logname='save_map.log'):
        logf = os.path.join(self.cfg.session_log_dir, logname)
        with open(logf, 'ab') as log:
            log.write(('\n=== %s  %s\n' % (time.strftime('%H:%M:%S'), ' '.join(cmd))).encode())
            log.flush()
            try:
                r = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL, timeout=timeout)
                return r.returncode
            except subprocess.TimeoutExpired:
                return None
            except OSError as e:
                log.write(('%s\n' % e).encode())
                return -1

    def _map_saver(self, path):
        rc = self._run_cmd(['rosrun', 'map_server', 'map_saver', '-f', path], 90)
        ok = rc == 0 and os.path.isfile(path + '.pgm') and os.path.isfile(path + '.yaml')
        if not ok:
            self._log('map_saver failed (%s). See %s' % (
                'timeout' if rc is None else 'code %s' % rc,
                os.path.join(self.cfg.session_log_dir, 'save_map.log')))
        return ok

    def _run_save(self, name, then_stop):
        path = os.path.join(self.cfg.maps_dir, name)
        os.makedirs(self.cfg.maps_dir, exist_ok=True)
        service = self.cfg.modes['mapping'].get('serialize_service', '/slam_toolbox/serialize_map')
        self._log('Saving occupancy grid → %s.pgm / .yaml' % path)
        ok = self._map_saver(path)
        self._log('Saving posegraph → %s.posegraph' % path)
        rc = self._run_cmd(['rosservice', 'call', service, "filename: '%s'" % path], 180)
        if rc != 0 or not os.path.isfile(path + '.posegraph'):
            ok = False
            self._log('serialize_map failed (%s).' % ('timeout' if rc is None else 'code %s' % rc))
        if ok:
            self.map_saved = name
            self._save_meta()
            self._log('Map "%s" saved (.pgm, .yaml, .posegraph).' % name)
        self.changed.emit()
        self.finished.emit('save', ok, name, None)
        if ok and then_stop:
            self.stop()

    # ---- navigate: goals -----------------------------------------------------
    def cancel_goal(self):
        cmd = self.cfg.modes['navigate'].get('cancel_cmd')
        if self.mode != 'navigate' or not cmd:
            return

        def run():
            rc, out = run_quiet(cmd, 15)
            self._log('Goal cancelled.' if rc == 0 else 'Cancel failed: %s' % out)
        threading.Thread(target=run, daemon=True).start()

    # ---- offline mapping (bag replay) ----------------------------------------
    def input_bag_for(self, bag, algo):
        """(input path, needs_prepare)."""
        acfg = self.cfg.modes['offline']['algorithms'][algo]
        stem = bag[:-4]
        if stem.endswith(acfg.get('input_suffix', '_input')):
            return bag, False
        out = stem + acfg.get('input_suffix', '_input') + '.bag'
        return out, not os.path.isfile(out)

    def start_offline(self, bag, algo, run_name):
        if self.busy() or self.mode:
            return
        inp, prep = self.input_bag_for(bag, algo)
        self._begin('offline', offline={
            'bag': bag, 'algo': algo, 'run': run_name, 'input': inp, 'prepare': prep,
            'phases': {}, 'progress': None, 'first_scan': False, 'roscore': False,
            'base_stopped': False, 'master_preexisting': False, 'saved': None})
        self._spawn(self._run_offline)

    def _phase(self, key, state):
        self.offline.setdefault('phases', {})[key] = state
        self._save_meta()
        self.changed.emit()

    def _run_offline(self):
        o = self.offline
        acfg = self.cfg.modes['offline']['algorithms'][o['algo']]
        ok, msg = False, ''
        try:
            # 1. input bag (robot still up; rosbag filter needs no master)
            self._phase('prepare', 'running')
            if o['prepare']:
                self._log('Preparing %s from %s. This reads the whole bag and can take '
                          'several minutes…' % (os.path.basename(o['input']),
                                                os.path.basename(o['bag'])))
                tmp = o['input'][:-4] + '.part.bag'
                self.pm.start('filter', ['rosbag', 'filter', o['bag'], tmp,
                                         acfg['input_filter']])
                while self.pm.alive('filter'):
                    self._sleep(1.0)
                self.pm.stop('filter', grace=2)
                if not os.path.isfile(tmp) or os.path.getsize(tmp) < 1000:
                    raise StepFailed('rosbag filter did not produce the input bag. Log:\n%s'
                                     % self.pm.tail('filter'))
                os.replace(tmp, o['input'])
                self._log('Input bag ready: %s' % os.path.basename(o['input']))
            else:
                self._log('Using %s as input.' % os.path.basename(o['input']))
            self._phase('prepare', 'done')

            # 2. stop the base
            self._phase('stop_base', 'running')
            svc = self.cfg.base['service']
            self._log('Stopping %s for the replay…' % svc)
            okb, m = basectl.sudo_systemctl('stop', svc)
            if not okb:
                raise StepFailed('Could not stop %s: %s' % (svc, m))
            o['base_stopped'] = True
            self._phase('stop_base', 'done')
            self._sleep(5.0)

            # 3. master: keep a remaining one, else start roscore
            self._phase('master', 'running')
            if master_run_id() is not None:
                o['master_preexisting'] = True
                rc, nodes = run_quiet(['rosnode', 'list'], 10)
                others = [n for n in nodes.split() if n != '/rosout'
                          and not n.startswith('/rr100_launcher_monitor')]
                if any(n in ('/slam_gmapping', '/slam_toolbox') for n in others):
                    raise StepFailed('A SLAM node is still running: %s' % ', '.join(others))
                self._log('A ROS master is still running; using it. Other nodes: %s'
                          % (', '.join(others) or 'none'))
            else:
                self._log('Starting roscore for the replay.')
                self.pm.start('roscore', ['roscore'])
                o['roscore'] = True
                self._wait('roscore', lambda: (master_run_id() is not None, 'no master yet'),
                           20, proc='roscore')
            self._phase('master', 'done')

            # 4. simulated time
            self._phase('sim_time', 'running')
            rc, out = run_quiet(['rosparam', 'set', 'use_sim_time', 'true'], 10)
            if rc != 0:
                raise StepFailed('Could not set use_sim_time: %s' % out)
            self.monitor_restart.emit()
            self._phase('sim_time', 'done')

            # 5. static TF from the bag, as ONE latched message
            self._phase('static_tf', 'running')
            self.pm.start('static_tf', ['rosrun', 'rr100_navigation',
                                        'publish_bag_static_tf.py', o['input']])
            pub_re = re.compile(r'^published \d+ static transforms', re.M)
            self._wait('Static TF', lambda: (bool(pub_re.search(self.pm.tail('static_tf', 5))),
                                             'not published yet'), 90, proc='static_tf')
            self._log(pub_re.findall(self.pm.tail('static_tf', 5))[-1])
            self._phase('static_tf', 'done')

            # 6. algorithm, fresh
            self._phase('algo', 'running')
            self._log('Starting %s' % acfg.get('label', o['algo']))
            self.pm.start('algo', acfg['cmd'])
            self._sleep(5.0)
            if not self.pm.alive('algo'):
                raise StepFailed('%s exited. Log:\n%s' % (o['algo'], self.pm.tail('algo')))
            self._phase('algo', 'done')

            # 7. play the bag
            self._phase('play', 'running')
            extra = self.cfg.modes['offline'].get('play_extra_args', [])
            self.pm.start('play', ['rosbag', 'play', '--clock', o['input']] + list(extra))
            t_play = time.monotonic()
            warned = False
            first = acfg.get('first_scan_text')
            while self.pm.alive('play'):
                self._sleep(1.0)
                o['progress'] = self._play_progress()
                if first and not o['first_scan'] and first in self.pm.tail('algo', 200):
                    o['first_scan'] = True
                    self._log('%s: "%s" — scans are being used.' % (o['algo'], first))
                if first and not o['first_scan'] and not warned \
                        and time.monotonic() - t_play > 30:
                    warned = True
                    self._log('WARNING: no "%s" after 30 s. Scans may be dropped '
                              '(static TF or clock problem). Check the algo log.' % first)
                if not self.pm.alive('algo'):
                    raise StepFailed('%s exited during the replay. Log:\n%s'
                                     % (o['algo'], self.pm.tail('algo')))
                self.changed.emit()
            if 'Done.' not in self.pm.tail('play', 5):
                self._log('rosbag play ended without "Done." — check the play log.')
            self._phase('play', 'done')

            # 8. save
            self._phase('save', 'running')
            path = os.path.join(self.cfg.maps_dir, o['run'])
            self._log('Saving %s.pgm / .yaml' % path)
            if not self._map_saver(path):
                raise StepFailed('map_saver did not save the map.')
            o['saved'] = o['run']
            self._phase('save', 'done')
            ok, msg = True, 'Saved maps/%s' % o['run']
            self._log('Replay finished. %s' % msg)
        except Cancelled:
            msg = 'Cancelled.'
            self._log('Replay cancelled.')
        except (StepFailed, RuntimeError, OSError) as e:
            msg = str(e)
            self._log('FAILED: %s' % e)
        for key, _ in OFFLINE_PHASES:
            if o.get('phases', {}).get(key) == 'running':
                self._phase(key, 'failed')
        self._teardown(keep_mode=True)
        part = o['input'][:-4] + '.part.bag'
        for leftover in (part, part + '.active'):
            if os.path.exists(leftover):
                os.remove(leftover)
                self._log('Removed unfinished %s' % os.path.basename(leftover))
        self._restore_after_offline()
        self.mode, self.mode_state = None, 'idle'
        self.pm.set_meta({})
        self.changed.emit()
        self.finished.emit('offline', ok, msg, o.get('saved'))

    def _play_progress(self):
        m = None
        for m in re.finditer(r'Duration:\s*([\d.]+)\s*/\s*([\d.]+)', self.pm.tail('play', 3)):
            pass
        if m:
            done, total = float(m.group(1)), float(m.group(2))
            return [done, total]
        return self.offline.get('progress')

    def _restore_after_offline(self):
        o = self.offline
        self.mode_state = 'restoring'
        self._phase('restore', 'running')
        if not o.get('roscore') and master_run_id() is not None:
            run_quiet(['rosparam', 'set', 'use_sim_time', 'false'], 10)
            self._log('use_sim_time set back to false.')
        problem = False
        if o.get('base_stopped'):
            svc = self.cfg.base['service']
            self._log('Starting %s again…' % svc)
            okb, m = basectl.sudo_systemctl('start', svc)
            if not okb:
                problem = True
                self._log('Could not start %s: %s' % (svc, m))
        self.monitor_restart.emit()
        if o.get('base_stopped') and not problem:
            t0 = time.monotonic()
            while time.monotonic() - t0 < float(self.cfg.base.get('start_timeout', 45)):
                if self._base_ready()[0]:
                    break
                time.sleep(0.5)
            if self._base_ready()[0]:
                self._log('Base is up again.')
            else:
                problem = True
                self._log('Base not up yet after the replay. Check it before driving.')
        self._phase('restore', 'failed' if problem else 'done')

    # ---- stop ------------------------------------------------------------------
    def stop(self):
        if self.mode is None:
            return
        if self._thread is not None and self._thread.is_alive():
            if self.mode_state in ('starting',) or self.mode == 'offline':
                self._cancel.set()      # the running sequence cleans up itself
            return
        if self.mode == 'offline':      # adopted replay: tear down and restore
            self._spawn(self._run_stop_offline)
        else:
            self._spawn(self._run_stop)

    def _run_stop(self):
        bag, mode = self.bag_path, self.mode
        self._teardown()
        msg = ''
        if bag:
            if os.path.exists(bag + '.active'):
                msg = ('%s was not closed cleanly. Repair it with:  rosbag reindex %s.active'
                       % (os.path.basename(bag), bag))
                self._log(msg)
                bag = None
            elif not os.path.isfile(bag):
                bag = None
        self.finished.emit('stop', True, msg, {'mode': mode, 'bag': bag})

    def _run_stop_offline(self):
        self._teardown(keep_mode=True)
        self._restore_after_offline()
        self.mode, self.mode_state = None, 'idle'
        self.pm.set_meta({})
        self.changed.emit()
        self.finished.emit('offline', False, 'Stopped.', None)

    def _teardown(self, keep_mode=False):
        self.mode_state = 'stopping'
        self.changed.emit()
        first = [('rosbag', 60, 'closing the bag file'), ('play', 10, ''),
                 ('filter', 10, ''), ('rviz', 5, '')]
        for name, grace, why in first:
            if self.pm.has(name):
                self._set_layer(name, 'stopping')
                self._log('Stopping %s%s' % (name, (' (%s)' % why) if why else ''))
                self.pm.stop(name, grace=grace, log=self._log)
                self._set_layer(name, 'stopped')
        for name in reversed(self.pm.names()):
            self._set_layer(name, 'stopping')
            self._log('Stopping %s' % name)
            ok = self.pm.stop(name, grace=20, log=self._log)
            self._set_layer(name, 'stopped' if ok else 'still running!')
        self.layers = []
        if not keep_mode:
            self.mode, self.mode_state = None, 'idle'
            self.pm.set_meta({})
            self._log('All launcher processes stopped. rr100.service was left running.')
        self.changed.emit()

    # ---- take over a session that survived a dropped connection --------------
    def adopt(self, meta, procs):
        self.pm.adopt(procs, meta)
        names = {p.name for p in procs}
        self.mode = meta.get('mode') or 'mapping'
        self.area = meta.get('area')
        self.bag_path = meta.get('bag') if 'rosbag' in names else None
        self.map_saved = meta.get('map_saved')
        self.nav_map = (meta.get('fmt') or {}).get('map')
        self.offline = meta.get('offline') or {}
        fmt = meta.get('fmt') or {}
        self.layers = [self.cfg.layer(n, fmt) for n in meta.get('layers', [])
                       if n in names and n in self.cfg.layer_defs]
        self.layer_status = {n: 'up' for n in names}
        if 'rosbag' in names:
            self.layer_status['rosbag'] = 'recording'
        if 'rviz' in names:
            self.layer_status['rviz'] = 'open'
        self.mode_state = 'running'
        self._log('Took over the running %s session (%s).' % (self.mode, ', '.join(sorted(names))))
        self.changed.emit()
