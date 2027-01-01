# SPDX-License-Identifier: MIT
"""Linux pre-launch companion. Place alongside launch.py in a staged host."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def windows(text, nested):
    ids = tuple(int(word, 0) for word in text.split())
    if len(ids) != 1 + int(nested) or any(i <= 0 or i > 0xffffffff for i in ids):
        raise ValueError('expected the current game window ID and, for nested sessions only, the outer window ID')
    return ids[0], ids[1] if nested else None


def idle(request, started):
    if request.stat().st_mtime_ns < started or request.read_text().strip() != 'OFF':
        raise ValueError('waiting for a fresh idle observer, abandon this activation')


def stop(*_):
    raise KeyboardInterrupt


def supervise(host, data, pad, device, started):
    nested = 'nested_display' in data
    prompt = 'Enter game and outer window IDs' if nested else 'Enter game window ID'
    print('Neutral controller ready. Start the isolated game now. Park and leave the observer idle.', flush=True)
    window, outer = windows(input(prompt + ' > '), nested)
    context = host.prepare(data, window, outer, prepared=device)
    os.chdir(data['work'])
    os.environ.update(context)
    idle(pad.FRAME.with_name('request'), started)
    args = [str(outer or window), str(window), '--trip' if nested else '--trip-window']
    child = subprocess.Popen([sys.executable, '-Bu', host.ROOT/'solo/engine.py'])
    try:
        signal.signal(signal.SIGCHLD, stop)
        if child.poll() is not None:
            raise RuntimeError('planner did not start')
        signal.setitimer(signal.ITIMER_REAL, max(.001, float(context['SILVERHAND_UNTIL']) - time.time()))
        print('Wait for ready. Return to the game and use the ordinary ride binding.', flush=True)
        pad.main(device, args)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGCHLD, signal.SIG_DFL)
        try:
            device.emit()
        finally:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('host.local.toml'))
    opts = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error('standby requires an interactive terminal')
    os.umask(0o077)
    folder = Path(__file__).resolve().parent
    if not (folder/'launch.py').is_file():
        folder = folder.parent
    sys.path.insert(0, str(folder))
    import launch
    data = launch.config(opts.config)
    os.environ['SILVERHAND_GAME'] = str(data['game'])
    launch.check_graph(data['lanes'])
    import pad
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGALRM, stop)
    signal.alarm(600)
    started = time.time_ns()
    device = pad.standby()
    try:
        time.sleep(.5)
        if not pad.sole_pad(device):
            raise RuntimeError('standby controller unavailable')
        supervise(launch, data, pad, device, started)
    finally:
        signal.alarm(0)
        os.close(device.fd)


if __name__ == '__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print('Session ended.')
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
