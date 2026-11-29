#!/usr/bin/env python3
"""
cpu_log.py - log CPU and memory of one process once per second, no extra packages.

Reads /proc directly. Output is pidstat-compatible (pidstat -u -r -h), so
ur43_compare.py --cpu label=<file> can read it.

  %CPU : share of ONE core (100 = one core fully busy; multi-threaded nodes
         such as slam_toolbox can exceed 100)
  RSS  : resident memory in kB

Usage:
  python3 cpu_log.py <pid> <outfile>        # stops when the process exits or on Ctrl-C
  python3 cpu_log.py $(pgrep -f slam_gmapping) cpu_gmapping_hall2.txt
"""
import os
import sys
import time

if len(sys.argv) != 3:
    sys.exit(__doc__)
pid, out = int(sys.argv[1]), sys.argv[2]
HZ = os.sysconf("SC_CLK_TCK")
PAGE_KB = os.sysconf("SC_PAGE_SIZE") // 1024


def sample():
    with open(f"/proc/{pid}/stat") as f:
        s = f.read()
    fields = s[s.rindex(")") + 2:].split()
    ticks = int(fields[11]) + int(fields[12])          # utime + stime
    rss_kb = int(fields[21]) * PAGE_KB
    return ticks, rss_kb


try:
    name = open(f"/proc/{pid}/comm").read().strip()
except FileNotFoundError:
    sys.exit(f"no process with pid {pid}")

with open(out, "w") as f:
    f.write(f"# cpu_log.py pid={pid} name={name} cores={os.cpu_count()}\n")
    f.write("# Time UID PID %CPU RSS Command\n")
    t0, (c0, _) = time.time(), sample()
    n = 0
    try:
        while True:
            time.sleep(1.0)
            t1 = time.time()
            c1, rss = sample()
            cpu = 100.0 * (c1 - c0) / HZ / (t1 - t0)
            f.write(f"{int(t1)} 0 {pid} {cpu:.1f} {rss} {name}\n")
            f.flush()
            t0, c0 = t1, c1
            n += 1
            if n % 10 == 0:
                print(f"\r{n} s  cpu {cpu:5.1f} %  rss {rss / 1024:6.1f} MB", end="", flush=True)
    except (FileNotFoundError, ProcessLookupError):
        print("\nprocess ended")
    except KeyboardInterrupt:
        print("\nstopped")
print(f"{n} samples written to {out}")
