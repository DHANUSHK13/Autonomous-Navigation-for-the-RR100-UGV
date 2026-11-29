#!/usr/bin/env python3
"""RR100 Mode Launcher — GUI that starts, watches and cleanly stops the
rr100_navigation functions on the robot.

Run (on the robot, from a sourced shell):
    rosrun rr100_navigation rr100_launcher.py              # the window
    rosrun rr100_navigation rr100_launcher.py --list       # what is running
    rosrun rr100_navigation rr100_launcher.py --stop-all   # stop leftovers, no window needed
"""
import os
import sys

# The launcher's modules live next to this file (scripts/launcher_core/).
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

if __name__ == '__main__':
    if '--list' in sys.argv or '--stop-all' in sys.argv:
        from launcher_core.session import cli
        sys.exit(cli(sys.argv[1:]))
    from launcher_core.gui import main
    sys.exit(main())
