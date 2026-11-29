"""1 · Map a new area (slam_toolbox live mapping, optional rosbag)."""
import datetime
import os

from PyQt5 import QtWidgets

from .modes import free_gb
from .widgets import NAME_RE, button, muted


class LayerTable(QtWidgets.QTableWidget):
    """Layer / status / rate rows for a running function."""

    def __init__(self, rows):
        super().__init__(len(rows), 3)
        self.rows = rows          # [(name, label, topic or None)]
        self.setHorizontalHeaderLabels(['Layer', 'Status', 'Rate / info'])
        self.verticalHeader().setVisible(False)
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        hh = self.horizontalHeader()
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)
        hh.setSectionResizeMode(1, QtWidgets.QHeaderView.Fixed)
        hh.setSectionResizeMode(2, QtWidgets.QHeaderView.Fixed)
        self.setColumnWidth(1, 100)
        self.setColumnWidth(2, 100)
        for r, (_, label, _) in enumerate(rows):
            for c, text in enumerate((label, '—', '')):
                self.setItem(r, c, QtWidgets.QTableWidgetItem(text))
        self.setMinimumHeight(30 * (len(rows) + 1) + 6)

    def update_rows(self, win, mode):
        r = win.runner
        mine = r.mode == mode
        for row, (name, _, topic) in enumerate(self.rows):
            status = r.layer_status.get(name, '—') if mine else '—'
            info = ''
            if name == 'rosbag':
                if mine and not r.bag_path:
                    status = 'off'
                elif mine and os.path.exists((r.bag_path or '') + '.active'):
                    info = '%.0f MB' % (os.path.getsize(r.bag_path + '.active') / 1e6)
            elif name == 'rviz' and mine and status == 'open' and not win.pm.alive('rviz'):
                status = 'closed'
            elif topic and status == 'up':
                st, txt = win.mon.topic_state(topic)
                info = txt if st == 'ok' else st.upper()
            self.item(row, 1).setText(status)
            self.item(row, 2).setText(info)


class MappingPage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName('page')
        self.mcfg = win.cfg.modes['mapping']
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(20, 8, 20, 12)
        outer.setSpacing(14)

        box1 = QtWidgets.QGroupBox('1 · Set up')
        v1 = QtWidgets.QVBoxLayout(box1)
        v1.addWidget(QtWidgets.QLabel('Area name (used for the map and the bag)'))
        self.area = QtWidgets.QLineEdit()
        self.area.setPlaceholderText('e.g. lab3 or hall3')
        v1.addWidget(self.area)
        v1.addSpacing(8)
        v1.addWidget(QtWidgets.QLabel('Record a rosbag of this drive?'))
        self.rec_yes = QtWidgets.QRadioButton('Record')
        self.rec_no = QtWidgets.QRadioButton("Don't record")
        self.rec_yes.setChecked(True)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(self.rec_yes)
        h.addWidget(self.rec_no)
        h.addStretch(1)
        v1.addLayout(h)
        self.bag_info = muted('', mono=True)
        v1.addWidget(self.bag_info)
        v1.addStretch(1)
        self.start_btn = button('Start mapping', 'primary')
        v1.addWidget(self.start_btn)
        v1.addWidget(muted('Drive slowly with the joystick and return to the start to close '
                           'the loop.'))

        box2 = QtWidgets.QGroupBox('2 · While driving')
        v2 = QtWidgets.QVBoxLayout(box2)
        rows = [(l['name'], l['label'], l.get('wait_topic'))
                for l in win.cfg.mode_layers('mapping')]
        rows += [('rosbag', 'rosbag record', None), ('rviz', 'RViz', None)]
        self.table = LayerTable(rows)
        v2.addWidget(self.table)
        self.rviz_btn = button('Reopen RViz')
        v2.addWidget(self.rviz_btn)
        v2.addStretch(1)
        self.stop_btn = button('Stop mapping', 'danger')
        v2.addWidget(self.stop_btn)

        box3 = QtWidgets.QGroupBox('3 · Save the map')
        v3 = QtWidgets.QVBoxLayout(box3)
        v3.addWidget(QtWidgets.QLabel('Map name in maps/'))
        self.save_name = QtWidgets.QLineEdit()
        v3.addWidget(self.save_name)
        v3.addWidget(muted('<name>.pgm + .yaml (map_saver)\n<name>.posegraph + .data '
                           '(slam_toolbox serialize)', mono=True))
        self.save_btn = button('Save map + posegraph')
        v3.addWidget(self.save_btn)
        self.saved_lbl = QtWidgets.QLabel('')
        self.saved_lbl.setStyleSheet('color: #0A403B;')
        v3.addWidget(self.saved_lbl)
        v3.addWidget(muted('You can save several times while driving; the last save counts. '
                           'Stopping without saving asks first.'))
        v3.addStretch(1)

        outer.addWidget(box1, 3)
        outer.addWidget(box2, 4)
        outer.addWidget(box3, 3)

        self.area.textChanged.connect(self._area_changed)
        self.rec_yes.toggled.connect(self._update_bag_info)
        self.start_btn.clicked.connect(self._start)
        self.save_btn.clicked.connect(lambda: self._save())
        self.stop_btn.clicked.connect(self.request_stop)
        self.rviz_btn.clicked.connect(win.runner.reopen_rviz)
        self._update_bag_info()

    def bag_path_for(self, area):
        date = datetime.date.today().isoformat()
        base = os.path.join(self.win.cfg.bags_dir, '%s_%s' % (area, date))
        path, n = base + '.bag', 2
        while os.path.exists(path) or os.path.exists(path + '.active'):
            path = '%s_%d.bag' % (base, n)
            n += 1
        return path

    def _area_changed(self, text):
        if not self.win.runner.mode:
            self.save_name.setText(text.strip())
        self._update_bag_info()

    def _update_bag_info(self):
        area = self.area.text().strip()
        if self.rec_yes.isChecked():
            name = os.path.basename(self.bag_path_for(area)) if NAME_RE.match(area) \
                else '<area>_<date>.bag'
            self.bag_info.setText('bags/%s\n%d topics (record_topics in launcher.yaml)'
                                  % (name, len(self.mcfg.get('record_topics', []))))
        else:
            self.bag_info.setText('No bag is recorded.')

    def _start(self):
        w = self.win
        area = self.area.text().strip()
        if not NAME_RE.match(area):
            QtWidgets.QMessageBox.warning(self, 'Area name', 'Use letters, digits, "_" or "-" '
                                          '(no spaces), starting with a letter or digit.')
            return
        if w.runner.mode or w.runner.busy():
            return
        bag = None
        if self.rec_yes.isChecked():
            bag = self.bag_path_for(area)
            free = free_gb(w.cfg.bags_dir)
            if free is not None and free < w.cfg.min_free_disk_gb:
                r = QtWidgets.QMessageBox.question(
                    self, 'Low disk space', 'Only %.1f GB free for bags. Record anyway?' % free)
                if r != QtWidgets.QMessageBox.Yes:
                    return
        self.save_name.setText(area)
        self.saved_lbl.setText('')
        w.runner.start_mapping(area, bag)

    def _confirm_overwrite(self, name):
        p = os.path.join(self.win.cfg.maps_dir, name)
        existing = [e for e in ('.pgm', '.yaml', '.posegraph', '.data') if os.path.exists(p + e)]
        if not existing:
            return True
        r = QtWidgets.QMessageBox.question(
            self, 'Map exists', 'maps/%s already exists (%s). Overwrite it?'
            % (name, ', '.join(existing)))
        return r == QtWidgets.QMessageBox.Yes

    def _save(self, then_stop=False):
        name = self.save_name.text().strip()
        if not NAME_RE.match(name):
            QtWidgets.QMessageBox.warning(self, 'Map name', 'Use letters, digits, "_" or "-".')
            return
        if not self._confirm_overwrite(name):
            return
        self.saved_lbl.setText('Saving…')
        self.win.runner.save_map(name, then_stop=then_stop)

    def request_stop(self):
        r = self.win.runner
        if r.mode_state == 'running' and not r.map_saved:
            ans = QtWidgets.QMessageBox.question(
                self, 'Map not saved', 'The map has not been saved yet. Save it before stopping?',
                QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard |
                QtWidgets.QMessageBox.Cancel)
            if ans == QtWidgets.QMessageBox.Cancel:
                return
            if ans == QtWidgets.QMessageBox.Save:
                self._save(then_stop=True)
                return
        r.stop()

    def refresh(self):
        r = self.win.runner
        mine = r.mode == 'mapping'
        idle = r.mode is None and not r.busy()
        for wdg in (self.area, self.rec_yes, self.rec_no, self.start_btn):
            wdg.setEnabled(idle)
        running = mine and r.mode_state == 'running'
        self.save_btn.setEnabled(running and not r.busy())
        self.save_name.setEnabled(running)
        self.rviz_btn.setEnabled(running and not self.win.pm.alive('rviz'))
        self.stop_btn.setEnabled(mine and r.mode_state in ('starting', 'running'))
        self.stop_btn.setText('Cancel start' if mine and r.mode_state == 'starting'
                              else 'Stop mapping')
        if mine and r.area and self.area.text() != r.area:
            self.area.setText(r.area)
        if mine and r.map_saved:
            self.saved_lbl.setText('Saved: maps/%s' % r.map_saved)
        self.table.update_rows(self.win, 'mapping')
