"""Load config/launcher.yaml and resolve its paths."""
import copy
import os
import time

import yaml

PACKAGE = 'rr100_navigation'


def find_package_path():
    """Source folder of rr100_navigation (where maps/ and bags/ live)."""
    try:
        import rospkg
        return rospkg.RosPack().get_path(PACKAGE)
    except Exception:
        # Fallback: this file is <pkg>/scripts/launcher_core/config.py
        here = os.path.dirname(os.path.realpath(__file__))
        return os.path.dirname(os.path.dirname(here))


class Config:
    TOPIC_DEFAULTS = {'label': '', 'expected_hz': None, 'min_hz': 0, 'stale': 2.0,
                      'source': '', 'continuous': True}

    def __init__(self, pkg_path=None, path=None):
        self.pkg = pkg_path or find_package_path()
        self.path = path or os.path.join(self.pkg, 'config', 'launcher.yaml')
        with open(self.path) as f:
            r = yaml.safe_load(f)
        self.raw = r
        self.maps_dir = self._p(r.get('maps_dir', 'maps'))
        self.bags_dir = self._p(r.get('bags_dir', 'bags'))
        self.rviz_dir = self._p(r.get('rviz_dir', 'rviz'))
        self.log_root = os.path.expanduser(r.get('log_dir', '~/.ros/rr100_launcher'))
        self.session_log_dir = os.path.join(self.log_root, time.strftime('%Y-%m-%d_%H%M%S'))
        self.state_file = os.path.join(self.log_root, 'state.json')
        self.min_free_disk_gb = float(r.get('min_free_disk_gb', 5))
        self.base = r['base']
        self.topics = r.get('topics', {}) or {}
        self.tf = r.get('tf', []) or []
        self.layer_defs = r.get('layers', {}) or {}
        self.modes = r.get('modes', {}) or {}

    def _p(self, p):
        p = os.path.expanduser(p)
        return p if os.path.isabs(p) else os.path.join(self.pkg, p)

    # ---- layers ----------------------------------------------------------------
    def layer(self, name, fmt=None):
        """Layer definition with its name, {placeholders} filled from fmt."""
        d = copy.deepcopy(self.layer_defs[name])
        d['name'] = name
        d.setdefault('label', name)
        if fmt:
            d['cmd'] = [c.format(**fmt) for c in d['cmd']]
        return d

    def mode_layers(self, mode, fmt=None):
        return [self.layer(n, fmt) for n in self.modes.get(mode, {}).get('layers', [])]

    # ---- watched things ----------------------------------------------------------
    def topic(self, name):
        d = dict(self.TOPIC_DEFAULTS, label=name)
        d.update(self.topics.get(name, {}) or {})
        return d

    def tf_entry(self, parent, child):
        for e in self.tf:
            if e['parent'] == parent and e['child'] == child:
                return e
        return {'parent': parent, 'child': child, 'static': False, 'stale': 2.0,
                'label': '%s -> %s' % (parent, child)}

    def watched_topics(self):
        names = set(self.topics)
        names.add(self.base['required_topic'])
        for d in self.layer_defs.values():
            if d.get('wait_topic'):
                names.add(d['wait_topic'])
        return sorted(names)

    def watched_tf(self):
        pairs = [(e['parent'], e['child']) for e in self.tf]
        extra = [tuple(self.base['required_tf'])]
        extra += [tuple(d['wait_tf']) for d in self.layer_defs.values() if d.get('wait_tf')]
        extra.append(('map', 'base_footprint'))     # robot position on the map (Navigate)
        for p in extra:
            if p not in pairs:
                pairs.append(p)
        return pairs
