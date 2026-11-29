"""5 · Maps & bags library (UR33 catalogue, UR34 documented map location)."""
import datetime
import os

from PyQt5 import QtCore, QtWidgets

from .widgets import (MetadataDialog, button, human_size, list_bags, list_maps, map_thumb,
                      muted, read_metadata)


def when(ts):
    return datetime.datetime.fromtimestamp(ts).strftime('%Y-%m-%d %H:%M')


class LibraryPage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName('page')
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(20, 8, 20, 12)

        box1 = QtWidgets.QGroupBox('Maps · %s' % win.cfg.maps_dir)
        v1 = QtWidgets.QVBoxLayout(box1)
        self.mtable = QtWidgets.QTableWidget(0, 4)
        self.mtable.setHorizontalHeaderLabels(['Map', 'Built with', 'Files', 'Saved'])
        self.mtable.setIconSize(QtCore.QSize(56, 56))
        self._setup(self.mtable)
        v1.addWidget(self.mtable)
        h1 = QtWidgets.QHBoxLayout()
        self.nav_btn = button('Navigate on this map')
        h1.addWidget(self.nav_btn)
        h1.addStretch(1)
        v1.addLayout(h1)
        outer.addWidget(box1, 1)

        box2 = QtWidgets.QGroupBox('Bags · %s' % win.cfg.bags_dir)
        v2 = QtWidgets.QVBoxLayout(box2)
        self.btable = QtWidgets.QTableWidget(0, 5)
        self.btable.setHorizontalHeaderLabels(['Bag', 'Size', 'Recorded', 'Catalogue',
                                               'Layout / notes'])
        self._setup(self.btable)
        v2.addWidget(self.btable)
        h2 = QtWidgets.QHBoxLayout()
        self.replay_btn = button('Replay with offline mapping')
        self.meta_btn = button('Add catalogue entry…')
        self.view_btn = button('View catalogue entry')
        for b in (self.replay_btn, self.meta_btn, self.view_btn):
            h2.addWidget(b)
        h2.addStretch(1)
        self.rescan_btn = button('Rescan')
        h2.addWidget(self.rescan_btn)
        v2.addLayout(h2)
        outer.addWidget(box2, 1)
        outer.addWidget(muted('Lists are read from the folders, so files copied in by hand also '
                              'appear. Bags without a catalogue entry are marked "missing".'))

        self.rescan_btn.clicked.connect(self.rescan)
        self.nav_btn.clicked.connect(self._navigate)
        self.replay_btn.clicked.connect(self._replay)
        self.meta_btn.clicked.connect(self._add_meta)
        self.view_btn.clicked.connect(self._view_meta)
        self.mtable.itemSelectionChanged.connect(self.refresh)
        self.btable.itemSelectionChanged.connect(self.refresh)
        self.maps, self.bags = [], []
        self.rescan()

    @staticmethod
    def _setup(t):
        t.verticalHeader().setVisible(False)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        t.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        t.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        t.horizontalHeader().setStretchLastSection(True)

    def rescan(self):
        cfg = self.win.cfg
        self.maps = list_maps(cfg.maps_dir)
        self.mtable.setRowCount(len(self.maps))
        for r, m in enumerate(self.maps):
            files = ['.pgm' if m['pgm'] else None, '.yaml',
                     '.posegraph' if m['posegraph'] else None]
            item = QtWidgets.QTableWidgetItem(map_thumb(m['pgm'], 56), m['name'])
            self.mtable.setItem(r, 0, item)
            self.mtable.setItem(r, 1, QtWidgets.QTableWidgetItem(
                'slam_toolbox' if m['posegraph'] else 'gmapping / map_saver only'))
            self.mtable.setItem(r, 2, QtWidgets.QTableWidgetItem(' '.join(f for f in files if f)))
            self.mtable.setItem(r, 3, QtWidgets.QTableWidgetItem(when(m['mtime'])))
            self.mtable.setRowHeight(r, 60)
        self.bags = list_bags(cfg.bags_dir)
        self.btable.setRowCount(len(self.bags))
        for r, b in enumerate(self.bags):
            meta = read_metadata(b['meta']) if b['meta'] else {}
            notes = ' · '.join(str(meta[k]) for k in ('layout', 'purpose', 'notes', 'description')
                               if meta.get(k))
            cells = (b['name'], human_size(b['size']), when(b['mtime']),
                     os.path.basename(b['meta']) if b['meta'] else 'missing', notes)
            for c, text in enumerate(cells):
                self.btable.setItem(r, c, QtWidgets.QTableWidgetItem(text))
        self.refresh()

    def _sel(self, table, items):
        rows = table.selectionModel().selectedRows() if table.selectionModel() else []
        return items[rows[0].row()] if rows and rows[0].row() < len(items) else None

    def _navigate(self):
        m = self._sel(self.mtable, self.maps)
        if m:
            self.win.navigate.select_map(m['name'])
            self.win.nav.setCurrentRow(2)

    def _replay(self):
        b = self._sel(self.btable, self.bags)
        if b:
            self.win.offline.select_bag(b['path'])
            self.win.nav.setCurrentRow(3)

    def _add_meta(self):
        b = self._sel(self.btable, self.bags)
        if not b or b['meta']:
            return
        dlg = MetadataDialog(b['path'], None, None, [], self)
        if dlg.exec_() == QtWidgets.QDialog.Accepted:
            self.win.log_line('Catalogued: %s' % dlg.write())
            self.rescan()

    def _view_meta(self):
        b = self._sel(self.btable, self.bags)
        if not b or not b['meta']:
            return
        try:
            with open(b['meta']) as f:
                text = f.read()
        except OSError as e:
            text = str(e)
        box = QtWidgets.QMessageBox(self)
        box.setWindowTitle(os.path.basename(b['meta']))
        box.setText(text)
        box.exec_()

    def refresh(self):
        idle = self.win.runner.mode is None
        m = self._sel(self.mtable, self.maps)
        b = self._sel(self.btable, self.bags)
        self.nav_btn.setEnabled(bool(m and m['posegraph']) and idle)
        self.replay_btn.setEnabled(bool(b) and idle)
        self.meta_btn.setEnabled(bool(b) and not b['meta'])
        self.view_btn.setEnabled(bool(b and b['meta']))
