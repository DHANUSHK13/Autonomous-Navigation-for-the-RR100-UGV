"""Shared look, small widgets and file helpers for the launcher pages."""
import datetime
import os
import re

import yaml
from PyQt5 import QtCore, QtGui, QtWidgets

NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
DOT = {'ok': '#3FB68B', 'slow': '#F79009', 'down': '#F04438', 'unknown': '#8E9A93'}

STYLE = """
QMainWindow, QWidget#page, QWidget#central { background: #E9ECE8; }
QFrame#topbar { background: #1B1F1D; }
QLabel#title { color: #F3F5F2; font-size: 15pt; font-weight: 600; }
QLabel#subtitle { color: #B8C2BC; font-family: monospace; }
QLabel[pill="true"] { color: #F3F5F2; border: 1px solid #3C4541; border-radius: 4px;
                      padding: 4px 8px; font-family: monospace; }
QListWidget#nav { background: #E1E5E2; border: none; border-right: 1px solid #C9CFCA;
                  font-size: 11pt; outline: 0; }
QListWidget#nav::item { padding: 10px 12px; color: #2F3733; }
QListWidget#nav::item:selected { background: #1B1F1D; color: white; }
QGroupBox { background: white; border: 1px solid #C9CFCA; border-radius: 8px;
            margin-top: 22px; padding: 14px 12px 12px 12px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: margin; left: 6px; padding: 0 4px; color: #4A524E; }
QGroupBox QLabel, QGroupBox QRadioButton, QGroupBox QCheckBox, QGroupBox QListWidget,
QGroupBox QComboBox, QGroupBox QTableWidget { font-weight: normal; }
QPushButton { min-height: 34px; padding: 0 14px; border-radius: 6px;
              border: 1px solid #A9B1AC; background: white; }
QPushButton:hover { background: #F3F5F2; }
QPushButton:disabled { color: #8E9A93; background: #F3F5F2; border-color: #D5DAD6; }
QPushButton[role="primary"] { background: #0F766E; color: white; border: none; font-weight: 600; }
QPushButton[role="primary"]:hover { background: #0C5F58; }
QPushButton[role="primary"]:disabled { background: #A9C9C5; color: #F3F5F2; }
QPushButton[role="danger"] { color: #B42318; border: 2px solid #B42318; font-weight: 600; }
QPushButton[role="danger"]:disabled { color: #D9A39D; border-color: #E8C4C0; }
QPushButton[role="card"] { text-align: left; padding: 16px; min-height: 110px;
                           border: 1px solid #C9CFCA; border-radius: 10px; font-size: 11pt; }
QLineEdit, QComboBox { min-height: 32px; padding: 0 8px; border: 1px solid #A9B1AC;
                       border-radius: 6px; background: white; }
QLineEdit { font-family: monospace; }
QPlainTextEdit#log { background: #1B1F1D; color: #C9D3CD; font-family: monospace;
                     border-radius: 6px; border: none; }
QTableWidget { border: none; font-family: monospace; gridline-color: #EEF1EE; }
QHeaderView::section { background: white; border: none; border-bottom: 1px solid #C9CFCA;
                       padding: 4px; color: #4A524E; }
QListWidget { border: 1px solid #D5DAD6; border-radius: 6px; }
QListWidget::item { padding: 6px; }
QListWidget::item:selected { background: #E3F1EE; color: #0A403B; }
QProgressBar { border: 1px solid #C9CFCA; border-radius: 5px; background: #E1E5E2;
               height: 14px; text-align: center; }
QProgressBar::chunk { background: #0F766E; border-radius: 4px; }
"""


def dot(state):
    return '<span style="color:%s">&#9679;</span>' % DOT.get(state, DOT['unknown'])


def pill(text=''):
    lbl = QtWidgets.QLabel(text)
    lbl.setProperty('pill', True)
    lbl.setTextFormat(QtCore.Qt.RichText)
    return lbl


def muted(text, mono=False):
    lbl = QtWidgets.QLabel(text)
    lbl.setWordWrap(True)
    lbl.setStyleSheet('color: #4A524E;%s' % (' font-family: monospace;' if mono else ''))
    return lbl


def button(text, role=None):
    b = QtWidgets.QPushButton(text)
    if role:
        b.setProperty('role', role)
    return b


def page_widget():
    w = QtWidgets.QWidget()
    w.setObjectName('page')
    return w


# ---- files -------------------------------------------------------------------
def list_maps(maps_dir):
    """Maps in maps/ (one per .yaml), newest first."""
    out = []
    try:
        names = os.listdir(maps_dir)
    except OSError:
        return out
    for f in names:
        if not f.endswith('.yaml'):
            continue
        stem = os.path.join(maps_dir, f[:-5])
        out.append({'name': f[:-5], 'stem': stem,
                    'pgm': stem + '.pgm' if os.path.exists(stem + '.pgm') else None,
                    'posegraph': os.path.exists(stem + '.posegraph'),
                    'mtime': os.path.getmtime(stem + '.yaml')})
    out.sort(key=lambda m: m['mtime'], reverse=True)
    return out


def find_metadata(bag_path):
    stem = bag_path[:-4] if bag_path.endswith('.bag') else bag_path
    for p in (stem + '_metadata.yaml', stem + '.metadata.yaml'):
        if os.path.isfile(p):
            return p
    return None


def read_metadata(path):
    try:
        with open(path) as f:
            d = yaml.safe_load(f)
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


def list_bags(bags_dir):
    """Finished .bag files (no .active / .part), newest first."""
    out = []
    try:
        names = os.listdir(bags_dir)
    except OSError:
        return out
    for f in names:
        if not f.endswith('.bag') or f.endswith('.part.bag'):
            continue
        p = os.path.join(bags_dir, f)
        out.append({'name': f, 'path': p, 'size': os.path.getsize(p),
                    'mtime': os.path.getmtime(p), 'meta': find_metadata(p)})
    out.sort(key=lambda b: b['mtime'], reverse=True)
    return out


def human_size(n):
    return '%.1f GB' % (n / 1e9) if n >= 1e9 else '%.0f MB' % (n / 1e6)


_thumbs = {}


def map_thumb(pgm, size=72):
    """Small preview of a map .pgm (cached)."""
    if not pgm:
        return QtGui.QIcon()
    key = (pgm, os.path.getmtime(pgm), size)
    if key not in _thumbs:
        pix = QtGui.QPixmap(pgm)
        if not pix.isNull():
            pix = pix.scaled(size, size, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
        _thumbs[key] = QtGui.QIcon(pix)
    return _thumbs[key]


# ---- bag catalogue dialog (UR33) ------------------------------------------------
class MetadataDialog(QtWidgets.QDialog):
    """Catalogue entry for a recorded bag, written next to the bag as
    <bag name>_metadata.yaml (same naming as the existing catalogue files)."""

    def __init__(self, bag_path, area, map_saved, topics, parent=None):
        super().__init__(parent)
        self.bag_path = bag_path
        self.setWindowTitle('Catalogue the recorded bag')
        self.setMinimumWidth(460)
        self.info = self._bag_info(bag_path)
        self.topics, self.map_saved = topics, map_saved

        lay = QtWidgets.QFormLayout(self)
        lay.addRow('Bag', QtWidgets.QLabel(os.path.basename(bag_path)))
        lay.addRow('Recorded', QtWidgets.QLabel('%s · %s · %s' % (
            self.info.get('recorded', '?'), self._dur(self.info.get('duration_s')),
            '%.0f MB' % self.info['size_mb'] if 'size_mb' in self.info else '?')))
        self.layout_box = QtWidgets.QComboBox()
        self.layout_box.setEditable(True)
        self.layout_box.addItems(['lab', 'hall', 'other'])
        if area:
            for i, name in enumerate(['lab', 'hall']):
                if area.lower().startswith(name):
                    self.layout_box.setCurrentIndex(i)
        lay.addRow('Layout', self.layout_box)
        self.purpose = QtWidgets.QLineEdit()
        self.purpose.setPlaceholderText('e.g. reference mapping drive')
        lay.addRow('Purpose', self.purpose)
        self.loop = QtWidgets.QCheckBox('Loop closed (returned to the start)')
        lay.addRow('', self.loop)
        self.notes = QtWidgets.QPlainTextEdit()
        self.notes.setPlaceholderText('people walking, doors open, …')
        self.notes.setFixedHeight(80)
        lay.addRow('Notes', self.notes)
        lay.addRow('', QtWidgets.QLabel('Saved as %s' % os.path.basename(self.meta_path())))
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Save |
                                        QtWidgets.QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        lay.addRow(bb)

    @staticmethod
    def _dur(s):
        return '?' if s is None else '%d:%02d' % (int(s) // 60, int(s) % 60)

    @staticmethod
    def _bag_info(path):
        info = {}
        try:
            info['size_mb'] = round(os.path.getsize(path) / 1e6, 1)
            import rosbag
            with rosbag.Bag(path) as b:
                t0, t1 = b.get_start_time(), b.get_end_time()
            info['duration_s'] = round(t1 - t0, 1)
            info['recorded'] = datetime.datetime.fromtimestamp(t0).strftime('%Y-%m-%d %H:%M')
        except Exception:
            pass
        return info

    def meta_path(self):
        stem = self.bag_path[:-4] if self.bag_path.endswith('.bag') else self.bag_path
        return stem + '_metadata.yaml'

    def write(self):
        entry = {'bag': os.path.basename(self.bag_path)}
        entry.update(self.info)
        entry.update({'layout': self.layout_box.currentText().strip(),
                      'purpose': self.purpose.text().strip(),
                      'loop_closed': self.loop.isChecked(),
                      'notes': self.notes.toPlainText().strip(),
                      'map': self.map_saved,
                      'topics': list(self.topics),
                      'catalogued_by': 'rr100_launcher'})
        with open(self.meta_path(), 'w') as f:
            yaml.safe_dump(entry, f, sort_keys=False, allow_unicode=True)
        return self.meta_path()
