#!/usr/bin/env python3
"""Run Nav3 in its own process group and clean up children on exit/signals."""
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import time
import threading

from diagnose_startup import failure_from_line, offer_after_failure


def group_exists(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def signal_group(pgid, sig):
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass


def main():
    if any(arg in ('-h', '--help') for arg in sys.argv[1:]):
        print(__doc__)
        print('Usage: python3 scripts/run_nav3.py [nav3.launch.py arguments]')
        print('Example: python3 scripts/run_nav3.py driver:=false chassis:=true')
        return 0
    root = Path(__file__).resolve().parents[1]
    requested_signal = None

    def request_stop(sig, _frame):
        nonlocal requested_signal
        requested_signal = sig

    # Install handlers before starting the child so shutdown during startup is handled.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    # Explicit tested overlays are sourced after the root environment. Historical
    # per-session launch scripts are not needed to select a verified build.
    extra_setups = [str(Path(p).expanduser().resolve())
                    for p in os.environ.get('NAV3_EXTRA_SETUPS', '').split(os.pathsep) if p]
    process = subprocess.Popen(
        ['bash', '-c', 'source "$1" || exit $?; count="$2"; shift 2; '
         'while ((count>0)); do source "$1" || exit $?; shift; count=$((count-1)); done; '
         'exec ros2 launch nav3_bringup nav3.launch.py "$@"',
         'nav3', str(root / 'scripts/source_env.bash'), str(len(extra_setups)),
         *extra_setups, *sys.argv[1:]],
        cwd=root, env=dict(os.environ, NAV3_WORKSPACE_ROOT=str(root)),
        start_new_session=True, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, bufsize=1)
    print(f'[Nav3 runner] launch PID/PGID={process.pid}', flush=True)
    lines = queue.Queue()
    def relay():
        for line in process.stdout:
            print(line, end='', flush=True)
            lines.put(line)
    reader = threading.Thread(target=relay, daemon=True)
    reader.start()
    startup_complete = False
    startup_failure = None
    try:
        while process.poll() is None and requested_signal is None:
            while not lines.empty():
                line = lines.get_nowait()
                if '[Nav3] 启动完成：' in line:
                    startup_complete = True
                startup_failure = startup_failure or failure_from_line(line, startup_complete)
            if startup_failure:
                break
            time.sleep(.1)
        if process.poll() is not None:
            reader.join(timeout=1)
            while not lines.empty():
                line = lines.get_nowait()
                if '[Nav3] 启动完成：' in line:
                    startup_complete = True
                startup_failure = startup_failure or failure_from_line(line, startup_complete)
            if process.returncode != 0 and not startup_complete:
                startup_failure = startup_failure or f'启动进程退出，退出码={process.returncode}'
        if startup_failure and requested_signal is None:
            offer_after_failure(startup_failure, root=root, launch_arguments=sys.argv[1:],
                                cancelled=lambda: requested_signal is not None)
    finally:
        # Let launch forward the first SIGINT itself. Sending it to both launch and
        # its children would deliver duplicate interrupts during Python cleanup.
        for sig, grace in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            if not group_exists(process.pid):
                break
            if sig == signal.SIGINT and process.poll() is None:
                try:
                    process.send_signal(sig)
                except ProcessLookupError:
                    pass
            else:
                signal_group(process.pid, sig)
            deadline = time.monotonic() + grace
            while group_exists(process.pid) and time.monotonic() < deadline:
                process.poll()  # Reap the launch parent even while waiting for descendants.
                time.sleep(.1)
        process.wait()
        reader.join(timeout=1)
        process.stdout.close()
    if requested_signal is not None:
        return 128 + requested_signal
    if startup_failure:
        return 1
    return process.returncode if process.returncode >= 0 else 128 - process.returncode


if __name__ == '__main__':
    raise SystemExit(main())
