"""3 · Offline mapping: replay a recorded bag through an alternative SLAM."""
import os
import re

from PyQt5 import QtCore, QtWidgets

from .modes import OFFLINE_PHASES
from .widgets import NAME_RE, button, human_size, list_bags, muted

ICON = {'done': '<span style="color:#0A7A4F">&#10004;</span>',
        'running': '<span style="color:#0F766E">&#9654;</span>',
        'failed': '<span style="color:#B42318">&#10008;</span>',
        None: '<span style="color:#8E9A93">&#9675;</span>'}


class OfflinePage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName('page')
        self.ocfg = win.cfg.modes['offline']
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(20, 8, 20, 12)
        outer.setSpacing(14)

        box1 = QtWidgets.QGroupBox('1 · Set up the run')
        v1 = QtWidgets.QVBoxLayout(box1)
        v1.addWidget(QtWidgets.QLabel('Recorded bag (bags/)'))
        self.bags = QtWidgets.QListWidget()
        v1.addWidget(self.bags, 1)
        form = QtWidgets.QFormLayout()
        self.algo = QtWidgets.QComboBox()
        for key, a in self.ocfg['algorithms'].items():
            self.algo.addItem(a.get('label', key), key)
        form.addRow('Algorithm', self.algo)
        self.run_name = QtWidgets.QLineEdit()
        form.addRow('Save as', self.run_name)
        v1.addLayout(form)
        self.input_info = muted('', mono=True)
        v1.addWidget(self.input_info)
        warn = QtWidgets.QLabel('<b>The robot cannot drive during a replay.</b> rr100.service '
                                'is stopped and ROS switches to simulated time. Both are '
                                'restored automatically when the run ends or is cancelled.')
        warn.setWordWrap(True)
        warn.setStyleSheet('background: #FFFAEB; border: 1px solid #FEC84B; border-radius: 6px;'
                           ' padding: 8px; color: #2F3733;')
        v1.addWidget(warn)
        h = QtWidgets.QHBoxLayout()
        self.rescan_btn = button('Rescan')
        h.addWidget(self.rescan_btn)
        h.addStretch(1)
        v1.addLayout(h)
        self.start_btn = button('Start replay', 'primary')
        v1.addWidget(self.start_btn)

        box2 = QtWidgets.QGroupBox('2 · Progress')
        v2 = QtWidgets.QVBoxLayout(box2)
        self.phase_lbls = {}
        for key, label in OFFLINE_PHASES:
            lbl = QtWidgets.QLabel()
            lbl.setTextFormat(QtCore.Qt.RichText)
            self.phase_lbls[key] = (lbl, label)
            v2.addWidget(lbl)
        v2.addSpacing(8)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setRange(0, 1000)
        v2.addWidget(self.progress)
        self.progress_lbl = muted('', mono=True)
        v2.addWidget(self.progress_lbl)
        self.first_scan = muted('')
        v2.addWidget(self.first_scan)
        v2.addStretch(1)
        self.cancel_btn = button('Cancel and restore robot', 'danger')
        v2.addWidget(self.cancel_btn)

        outer.addWidget(box1, 5)
        outer.addWidget(box2, 4)

        self.rescan_btn.clicked.connect(self.rescan)
        self.bags.currentItemChanged.connect(lambda *_: self._selection_changed())
        self.algo.currentIndexChanged.connect(lambda *_: self._selection_changed())
        self.start_btn.clicked.connect(self._start)
        self.cancel_btn.clicked.connect(lambda: win.runner.stop())
        self.rescan()

    # ---- bag list ----
    def rescan(self):
        current = self.selected()
        self.bags.clear()
        for b in list_bags(self.win.cfg.bags_dir):
            text = '%s\n%s%s' % (b['name'], human_size(b['size']),
                                 '  · catalogued' if b['meta'] else '')
            it = QtWidgets.QListWidgetItem(text)
            it.setData(QtCore.Qt.UserRole, b['path'])
            self.bags.addItem(it)
            if b['path'] == current:
                self.bags.setCurrentItem(it)
        if self.bags.currentItem() is None and self.bags.count():
            self.bags.setCurrentRow(0)
        self._selection_changed()

    def selected(self):
        it = self.bags.currentItem()
        return it.data(QtCore.Qt.UserRole) if it else None

    def select_bag(self, path):
        self.rescan()
        for i in range(self.bags.count()):
            if self.bags.item(i).data(QtCore.Qt.UserRole) == path:
                self.bags.setCurrentRow(i)

    def _algo(self):
        return self.algo.currentData()

    def default_run_name(self, bag, algo):
        acfg = self.ocfg['algorithms'][algo]
        stem = os.path.basename(bag)[:-4]
        suffix = acfg.get('input_suffix', '_input')
        prefix = stem[:-len(suffix)] if stem.endswith(suffix) else \
            re.sub(r'_\d{4}-\d{2}-\d{2}.*$', '', stem)
        n = 1
        while os.path.exists(os.path.join(self.win.cfg.maps_dir,
                                          '%s_%s_run%d.yaml' % (prefix, algo, n))):
            n += 1
        return '%s_%s_run%d' % (prefix, algo, n)

    def _selection_changed(self):
        bag, algo = self.selected(), self._algo()
        if not bag or not algo:
            self.input_info.setText('Choose a bag.')
            return
        if not self.win.runner.mode:
            self.run_name.setText(self.default_run_name(bag, algo))
        inp, prep = self.win.runner.input_bag_for(bag, algo)
        if inp == bag:
            self.input_info.setText('Input: used as-is (already an input bag for %s)' % algo)
        elif prep:
            self.input_info.setText('Input: will be prepared first as\n%s\n(drops raw cloud, '
                                    '/map and map → odom; can take minutes for big bags)'
                                    % os.path.basename(inp))
        else:
            self.input_info.setText('Input: reuses %s' % os.path.basename(inp))

    def _start(self):
        w = self.win
        bag, algo, name = self.selected(), self._algo(), self.run_name.text().strip()
        if not bag or w.runner.mode or w.runner.busy():
            return
        if not NAME_RE.match(name):
            QtWidgets.QMessageBox.warning(self, 'Name', 'Use letters, digits, "_" or "-".')
            return
        if os.path.exists(os.path.join(w.cfg.maps_dir, name + '.yaml')):
            r = QtWidgets.QMessageBox.question(self, 'Map exists',
                                               'maps/%s already exists. Overwrite it?' % name)
            if r != QtWidgets.QMessageBox.Yes:
                return
        r = QtWidgets.QMessageBox.question(
            self, 'Start replay', 'This stops %s (the robot cannot drive) and replays\n%s\n'
            'through %s. Everything is restored afterwards.\n\nStart now?'
            % (w.cfg.base['service'], os.path.basename(bag), algo))
        if r == QtWidgets.QMessageBox.Yes:
            w.runner.start_offline(bag, algo, name)

    # ---- refresh ----
    def refresh(self):
        r = self.win.runner
        mine = r.mode == 'offline' or (r.offline and r.mode is None)
        idle = r.mode is None and not r.busy()
        for wdg in (self.bags, self.algo, self.run_name, self.rescan_btn, self.start_btn):
            wdg.setEnabled(idle)
        self.cancel_btn.setEnabled(r.mode == 'offline' and r.mode_state != 'restoring')
        phases = (r.offline or {}).get('phases', {}) if mine else {}
        for key, (lbl, label) in self.phase_lbls.items():
            st = phases.get(key)
            lbl.setText('%s&nbsp;&nbsp;%s' % (ICON.get(st, ICON[None]),
                                              ('<b>%s</b>' % label) if st == 'running' else label))
        prog = (r.offline or {}).get('progress') if mine else None
        if prog and prog[1] > 0:
            self.progress.setRange(0, 1000)
            self.progress.setValue(int(1000 * min(prog[0] / prog[1], 1.0)))
            self.progress_lbl.setText('bag time %.0f / %.0f s' % tuple(prog))
        elif mine and phases.get('play') == 'running':
            self.progress.setRange(0, 0)        # busy indicator
            self.progress_lbl.setText('playing…')
        else:
            self.progress.setRange(0, 1000)
            self.progress.setValue(1000 if phases.get('play') == 'done' else 0)
            self.progress_lbl.setText('')
        if mine and phases.get('play'):
            ok = (r.offline or {}).get('first_scan')
            self.first_scan.setText('Scans are being used ("Registering First Scan").' if ok
                                    else 'Waiting for the first scan…')
        else:
            self.first_scan.setText('')
