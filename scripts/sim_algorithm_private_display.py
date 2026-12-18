#!/usr/bin/env python3
"""Run one simulation command with a private, hardware-accelerated X display."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import tempfile
import time


def write_json(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)


def available_display():
    for number in range(192, 220):
        socket = Path(f'/tmp/.X11-unix/X{number}')
        lock = Path(f'/tmp/.X{number}-lock')
        if not socket.exists() and not lock.exists():
            return f':{number}', socket, lock
    raise RuntimeError('no private display slot is available')


def run(xvfb, evidence, command):
    requested_stop = None

    def stop(signum, _frame):
        nonlocal requested_stop
        requested_stop = signal.Signals(signum).name

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    display, socket, lock = available_display()
    summary = {'display': display, 'xvfb_sha256': hashlib.sha256(xvfb.read_bytes()).hexdigest(),
               'xvfb': str(xvfb), 'command': command, 'command_exit': None, 'error': None}
    status = 1
    with tempfile.TemporaryDirectory(prefix='ds-nav-display-') as directory:
        auth = Path(directory) / 'Xauthority'
        auth.touch(mode=0o600)
        subprocess.run(['xauth', '-f', str(auth), 'add', display, '.', secrets.token_hex(16)],
                       check=True, capture_output=True)
        environment = dict(os.environ, DISPLAY=display, XAUTHORITY=str(auth),
                           __NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
                           __VK_LAYER_NV_optimus='NVIDIA_only')
        with evidence.with_suffix('.xvfb.log').open('x') as log:
            xserver = subprocess.Popen([str(xvfb), display, '-nolisten', 'tcp',
                                        '-screen', '0', '800x600x24', '-auth', str(auth)],
                                       stdout=log, stderr=log, start_new_session=True)
            try:
                deadline = time.monotonic() + 5
                while not (socket.is_socket() and lock.is_file()
                           and lock.read_text().strip() == str(xserver.pid)):
                    if requested_stop or xserver.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('private X server did not become ready')
                    time.sleep(.05)
                driver = subprocess.run(['glxinfo', '-B'], env=environment,
                                        timeout=5, capture_output=True, text=True)
                renderer = next((line.strip() for line in driver.stdout.splitlines()
                                 if 'OpenGL renderer string:' in line), '')
                summary.update(renderer=renderer, glx_status=driver.returncode, glx_stderr=driver.stderr)
                if driver.returncode or 'NVIDIA' not in renderer:
                    raise RuntimeError('private display did not select the NVIDIA renderer')
                if requested_stop:
                    raise InterruptedError(requested_stop)
                print(renderer, flush=True)
                child = subprocess.Popen(command, env=environment, start_new_session=True)
                notified = False
                while child.poll() is None:
                    if xserver.poll() is not None:
                        summary['error'] = f'private X server exited during the command ({xserver.returncode})'
                    if (requested_stop or summary['error']) and not notified:
                        child.send_signal(signal.SIGINT)
                        notified = True
                    time.sleep(.1)
                status = child.returncode
                summary['command_exit'] = status
            except (OSError, RuntimeError, InterruptedError, subprocess.TimeoutExpired) as exc:
                summary['error'] = str(exc)
            finally:
                if xserver.poll() is None:
                    xserver.terminate()
                    try:
                        xserver.wait(5)
                    except subprocess.TimeoutExpired:
                        xserver.kill()
                        xserver.wait(3)
                        summary['error'] = summary['error'] or 'private display required forced shutdown'
                summary.update(xserver_exit=xserver.returncode,
                               private_display_removed=not lock.exists() and not socket.exists(),
                               stop_reason=requested_stop)
    write_json(evidence, summary)
    return status or bool(summary['error'] or not summary['private_display_removed'] or requested_stop)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--xvfb', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command or args.evidence.exists() or args.evidence.with_suffix('.xvfb.log').exists():
        parser.error('new evidence paths and a command are required')
    return run(args.xvfb.resolve(strict=True), args.evidence.resolve(), command)


if __name__ == '__main__':
    raise SystemExit(main())
