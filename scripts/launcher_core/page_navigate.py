"""2 · Navigate on a saved map (slam_toolbox localization + move_base)."""
import math
import time

from PyQt5 import QtCore, QtWidgets

from .modes import GOAL_STATUS
from .page_mapping import LayerTable
from .widgets import button, list_maps, map_thumb, muted


class NavigatePage(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.setObjectName('page')
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(20, 8, 20, 12)
        outer.setSpacing(14)

        # ---- map choice ----
        box1 = QtWidgets.QGroupBox('1 · Choose a saved map')
        v1 = QtWidgets.QVBoxLayout(box1)
        self.maps = QtWidgets.QListWidget()
        self.maps.setIconSize(QtCore.QSize(72, 72))
        v1.addWidget(self.maps, 1)
        v1.addWidget(muted('Only maps with a .posegraph are listed: slam_toolbox localization '
                           'needs it. gmapping maps are in Maps & bags.'))
        h = QtWidgets.QHBoxLayout()
        self.rescan_btn = button('Rescan')
        h.addWidget(self.rescan_btn)
        h.addStretch(1)
        v1.addLayout(h)
        self.start_btn = button('Start navigation', 'primary')
        v1.addWidget(self.start_btn)

        # ---- running layers ----
        box2 = QtWidgets.QGroupBox('2 · Layers')
        v2 = QtWidgets.QVBoxLayout(box2)
        rows = [(l['name'], l['label'], l.get('wait_topic'))
                for l in win.cfg.mode_layers('navigate', {'map': ''})]
        rows += [('rviz', 'RViz', None)]
        self.table = LayerTable(rows)
        v2.addWidget(self.table)
        self.rviz_btn = button('Reopen RViz')
        v2.addWidget(self.rviz_btn)
        v2.addStretch(1)
        v2.addWidget(muted('The joystick always overrides move_base (twist_mux priority 10 over '
                           '1) and the e-stop blocks everything. The launcher does not change '
                           'these priorities.'))
        self.stop_btn = button('Stop navigation', 'danger')
        v2.addWidget(self.stop_btn)

        # ---- in RViz / goal ----
        box3 = QtWidgets.QGroupBox('3 · In RViz')
        v3 = QtWidgets.QVBoxLayout(box3)
        self.step1 = QtWidgets.QLabel()
        self.step1.setWordWrap(True)
        self.step1.setTextFormat(QtCore.Qt.RichText)
        v3.addWidget(self.step1)
        step2 = QtWidgets.QLabel('<b>2. Click a target.</b> Use <b>Publish Point</b> and click '
                                 'on the map. The robot drives there, facing from where it '
                                 'stands toward the point. A new click replaces the goal. '
                                 '2D Nav Goal also works.')
        step2.setWordWrap(True)
        v3.addWidget(step2)
        v3.addSpacing(8)
        self.goal = QtWidgets.QLabel('—')
        self.goal.setTextFormat(QtCore.Qt.RichText)
        self.goal.setStyleSheet('font-family: monospace; background: #F3F5F2; '
                                'border-radius: 6px; padding: 10px;')
        self.goal.setWordWrap(True)
        v3.addWidget(self.goal)
        self.cancel_btn = button('Cancel goal', 'danger')
        v3.addWidget(self.cancel_btn)
        v3.addStretch(1)

        outer.addWidget(box1, 3)
        outer.addWidget(box2, 3)
        outer.addWidget(box3, 4)

        self.rescan_btn.clicked.connect(self.rescan)
        self.start_btn.clicked.connect(self._start)
        self.stop_btn.clicked.connect(lambda: win.runner.stop())
        self.cancel_btn.clicked.connect(win.runner.cancel_goal)
        self.rviz_btn.clicked.connect(win.runner.reopen_rviz)
        self.maps.currentItemChanged.connect(lambda *_: self.refresh())
        self.rescan()

    def rescan(self):
        current = self.selected()
        self.maps.clear()
        for m in list_maps(self.win.cfg.maps_dir):
            if not m['posegraph']:
                continue
            it = QtWidgets.QListWidgetItem(map_thumb(m['pgm']), '%s\n.pgm .yaml .posegraph'
                                           % m['name'])
            it.setData(QtCore.Qt.UserRole, m['name'])
            self.maps.addItem(it)
            if m['name'] == current:
                self.maps.setCurrentItem(it)
        if self.maps.currentItem() is None and self.maps.count():
            self.maps.setCurrentRow(0)

    def selected(self):
        it = self.maps.currentItem()
        return it.data(QtCore.Qt.UserRole) if it else None

    def select_map(self, name):
        self.rescan()
        for i in range(self.maps.count()):
            if self.maps.item(i).data(QtCore.Qt.UserRole) == name:
                self.maps.setCurrentRow(i)

    def _start(self):
        name = self.selected()
        if name and not self.win.runner.mode:
            self.win.runner.start_navigate(name)

    def _goal_text(self):
        st = self.win.mon.status
        nav = st.get('nav') or {}
        robot = (st.get('tf') or {}).get('map>base_footprint') or {}
        lines = []
        goal = nav.get('goal')
        res = nav.get('result')
        if goal:
            state = 'driving'
            replaced = res and res.get('status') == 2 and \
                abs(res.get('time', 0) - nav.get('goal_time', 0)) < 2.0   # new click preempted it
            if res and res.get('time', 0) >= nav.get('goal_time', 0) and not replaced:
                state = GOAL_STATUS.get(res.get('status'), str(res.get('status')))
            lines.append('goal    x %.2f  y %.2f m' % tuple(goal))
            if robot.get('ok') and robot.get('xy'):
                rx, ry = robot['xy']
                lines.append('robot   x %.2f  y %.2f m' % (rx, ry))
                lines.append('to go   %.2f m' % math.hypot(goal[0] - rx, goal[1] - ry))
            color = {'REACHED': '#0A7A4F', 'ABORTED': '#B42318'}.get(state, '#7A2E0E')
            lines.append('status  <b style="color:%s">%s</b>' % (color, state))
            if res and res.get('text') and state not in ('driving',):
                lines.append('        %s' % res['text'])
            if res and res.get('time'):
                lines.append('        (%s)' % time.strftime('%H:%M:%S',
                                                            time.localtime(res['time'])))
        else:
            lines.append('No goal sent yet.')
        return '<br>'.join(l.replace('  ', '&nbsp;&nbsp;') for l in lines)

    def refresh(self):
        r, mon = self.win.runner, self.win.mon
        mine = r.mode == 'navigate'
        idle = r.mode is None and not r.busy()
        running = mine and r.mode_state == 'running'
        name = self.selected()
        self.maps.setEnabled(idle)
        self.rescan_btn.setEnabled(idle)
        self.start_btn.setEnabled(idle and bool(name))
        self.start_btn.setText('Start navigation on %s' % (r.nav_map if mine else (name or '…')))
        self.stop_btn.setEnabled(mine and r.mode_state in ('starting', 'running'))
        self.stop_btn.setText('Cancel start' if mine and r.mode_state == 'starting'
                              else 'Stop navigation')
        self.cancel_btn.setEnabled(running)
        self.rviz_btn.setEnabled(running and not self.win.pm.alive('rviz'))
        loc_ok = running and mon.tf_state('map', 'odom')[0]
        self.step1.setText('<b>1. Set the start pose.</b> Use <b>2D Pose Estimate</b> where the '
                           'robot really stands; localization otherwise starts at the mapping '
                           'start pose. Done when the scan lines up with the map walls.<br>'
                           '<span style="color:%s">%s</span>'
                           % ('#0A7A4F' if loc_ok else '#4A524E',
                              'map → odom is published' if loc_ok else
                              'waiting for localization'))
        self.goal.setText(self._goal_text() if running else '—')
        self.table.update_rows(self.win, 'navigate')
