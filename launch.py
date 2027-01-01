"""Run a supervised Linux host against a separate, already-open game window."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tomllib

ROOT = Path(__file__).resolve().parent
MOD = 'bin/x64/plugins/cyber_engine_tweaks/mods/SilverhandAutopilot'
sys.path[:0] = [str(ROOT/'solo'),str(ROOT/'independent')]


def config(path):
    data = tomllib.loads(path.read_text())
    known = {'work','game','lanes','seconds','nested_display','nested_auth','settings'}
    if set(data)-known or not {'work','game','lanes'} <= data.keys():
        raise ValueError('use the work, game and lanes fields in host.example.toml')
    if ('nested_display' in data) != ('nested_auth' in data):
        raise ValueError('nested display and authority must be configured together')
    seconds = data.setdefault('seconds',3400)
    if type(seconds) is not int or not 1 <= seconds <= 3600:
        raise ValueError('session duration must be 1–3600 seconds')
    for key in data.keys()-{'seconds','nested_display'}:
        data[key] = (path.resolve().parent/Path(data[key]).expanduser()).resolve()
    mod = data['game']/MOD
    if not (mod/'init.lua').is_file():
        raise ValueError('missing SilverhandAutopilot CET entry point')
    if (mod.parent/'RoadPilot'/'init.lua').exists():
        raise ValueError('use a separate profile without the previous controller')
    dyn=mod.parent/'SilverhandDynamics'
    data['physics']='street' if dyn.exists() else 'standard'
    if dyn.exists():
        if any((mod.parent/x).exists() for x in ('SilverhandHandling','CityAxlesPOC','Corsapunk')):
            raise ValueError('conflicting physics writer')
        if (not (dyn/'profile').is_file() or (dyn/'profile').read_text().strip()!='street' or
                (dyn/'rig').exists() or (dyn/'model').exists() or not (dyn/'init.lua').is_file() or
                'street-xinput-1' not in (dyn/'init.lua').read_text()):
            raise ValueError('requires the compatible Street hybrid')
        import hashlib
        dll=data['game']/'red4ext/plugins/SilverhandDynamics/SilverhandDynamics.dll'
        if (not dll.is_file() or hashlib.sha256(dll.read_bytes()).hexdigest()!=
                'dfcba2c2126d908acbac67aa98900ef9d30aaa800b7ce74b124e3d2be04c7a15'):
            raise ValueError('missing or unverified Street DLL')
    if not data['lanes'].is_file():
        raise ValueError('supply a local lane graph')
    if 'nested_auth' in data and not data['nested_auth'].is_file():
        raise ValueError('missing nested display authority')
    return data


def check_graph(path):
    from network import Network
    from routes import link_merges
    net = Network.load(path)
    if not net.lanes:
        raise ValueError('empty lane graph')
    net.add_changes()
    link_merges(net)
    return len(net.lanes)


def check_window(window, expected, env):
    if not window or window <= 0:
        raise ValueError('provide the current X11 window ID')
    result = subprocess.run(['xprop','-id',hex(window),'WM_CLASS'],
                            capture_output=True,text=True,env=env,timeout=4,check=True)
    if expected not in result.stdout:
        raise ValueError(f'expected {expected} window')


def prepare(data, window, outer, *, prepared=None):
    env = dict(os.environ, SILVERHAND_GAME=str(data['game']), SILVERHAND_LANES=str(data['lanes']),
               SILVERHAND_SETTINGS=str(data.get('settings',os.devnull)),
               SILVERHAND_UNTIL=str(time.time()+data['seconds']))
    env['SILVERHAND_PHYSICS']=data.get('physics','standard')
    if bool(outer) != ('nested_display' in data):
        raise ValueError('--outer-window is required for nested display only')
    if outer:
        check_window(outer,'Xephyr',env)
        env.update(SILVERHAND_AUTH=str(data['nested_auth']),SILVERHAND_DISPLAY=data['nested_display'])
        inner = dict(env, DISPLAY=data['nested_display'],XAUTHORITY=str(data['nested_auth']))
    else:
        inner = env
    check_window(window,'steam_app_1091500',inner)
    work = data['work']
    work.mkdir(mode=0o700,parents=True,exist_ok=True)
    if work.stat().st_uid!=os.getuid() or work.stat().st_mode & 0o077:
        raise ValueError('use a private working directory with mode 0700')
    for name in ('cancel','alert','recording','driver.sock'):
        if (work/name).exists():
            raise ValueError(f'session directory has {name}, refusing to launch')
    from pad import sole_pad,controllers
    if prepared is not None:
        if not sole_pad(prepared):
            raise ValueError('standby controller changed')
    elif controllers() or not os.access('/dev/uinput',os.W_OK):
        raise ValueError('disconnect other controllers and check uinput access')
    return env


def run(data, window, outer):
    env = prepare(data,window,outer)
    work = data['work']
    args = [str(outer or window),str(window),'--trip' if outer else '--trip-window']
    children = []
    try:
        for program in ([ROOT/'independent/pad.py',*args],[ROOT/'solo/engine.py']):
            children.append(subprocess.Popen([sys.executable,'-B','-u',*program],cwd=work,env=env))
        while time.time()<float(env['SILVERHAND_UNTIL']):
            if any((work/name).exists() for name in ('cancel','alert')):
                break
            if any(child.poll() is not None for child in children):
                raise RuntimeError('host component exited')
            time.sleep(.1)
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
        for child in children:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('check','run'))
    parser.add_argument('--config',type=Path,default=Path('host.local.toml'))
    parser.add_argument('--window',type=lambda text:int(text,0))
    parser.add_argument('--outer-window',type=lambda text:int(text,0))
    args = parser.parse_args()
    data = config(args.config)
    if args.action=='check':
        print('CET entry present, graph loaded with',check_graph(data['lanes']),'lanes')
        return
    if not args.window:
        parser.error('run requires --window')
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    os.umask(0o077)
    run(data,args.window,args.outer_window)


if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError,ValueError,RuntimeError,KeyError,TypeError,subprocess.SubprocessError) as error:
        sys.exit(str(error))
