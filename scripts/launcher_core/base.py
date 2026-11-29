"""The only things the launcher does to the vendor base: ask systemd about
rr100.service, and start / stop / restart that service. It never kills or
restarts individual vendor nodes."""
import subprocess

SYSTEMCTL = '/usr/bin/systemctl'

SUDOERS_HINT = (
    'The launcher needs permission to run systemctl for rr100.service without a '
    'password. Add it once with:\n'
    '  sudo visudo -f /etc/sudoers.d/rr100_launcher\n'
    'and put this single line in the file (replace "user" if your login differs):\n'
    '  user ALL=(root) NOPASSWD: /usr/bin/systemctl start rr100.service, '
    '/usr/bin/systemctl stop rr100.service, /usr/bin/systemctl restart rr100.service')


def service_state(service):
    """'active', 'inactive', 'failed', 'activating', ... or 'unknown'."""
    try:
        r = subprocess.run([SYSTEMCTL, 'is-active', service], capture_output=True,
                           text=True, timeout=5)
        return r.stdout.strip() or 'unknown'
    except (OSError, subprocess.TimeoutExpired):
        return 'unknown'


def sudo_systemctl(action, service, timeout=90):
    """Run `sudo -n systemctl <action> <service>`. Returns (ok, message)."""
    assert action in ('start', 'stop', 'restart')
    try:
        r = subprocess.run(['sudo', '-n', SYSTEMCTL, action, service],
                           capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return False, 'systemctl %s %s timed out' % (action, service)
    except OSError as e:
        return False, str(e)
    if r.returncode == 0:
        return True, ''
    err = (r.stderr or r.stdout).strip()
    if 'password' in err.lower():
        return False, SUDOERS_HINT
    return False, err or ('systemctl %s failed (code %d)' % (action, r.returncode))
