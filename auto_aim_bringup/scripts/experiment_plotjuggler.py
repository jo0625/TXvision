#!/usr/bin/env python3
"""Forward shutdown to PlotJuggler and report an intentional SIGINT as a normal stop."""
from pathlib import Path
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_prefix


def run(command):
    child = subprocess.Popen(command)
    requested_signal = None

    def forward(signum, _frame):
        nonlocal requested_signal
        requested_signal = signum
        child.send_signal(signum)

    signal.signal(signal.SIGINT, forward)
    signal.signal(signal.SIGTERM, forward)
    code = child.wait()
    if requested_signal == signal.SIGINT and code == -signal.SIGINT:
        return 0
    return code if code >= 0 else 128 - code


def main():
    executable = Path(get_package_prefix('plotjuggler')) / 'lib/plotjuggler/plotjuggler'
    return run([str(executable), *sys.argv[1:]])


if __name__ == '__main__':
    sys.exit(main())
