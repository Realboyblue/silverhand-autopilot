"""Assemble the two CET sources as one mod with one callback per event."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VERSION = '1.0.0-alpha.8'
PRODUCT = 'SilverhandAutopilot'
MOD = 'bin/x64/plugins/cyber_engine_tweaks/mods/' + PRODUCT
DISPATCH = """local hooks={}
local function listen(event,fn)
    if not hooks[event] then
        hooks[event]={}
        registerForEvent(event,function(...)
            for _,callback in ipairs(hooks[event]) do callback(...) end
        end)
    end
    table.insert(hooks[event],fn)
end
"""


def render():
    return DISPATCH + (ROOT/'independent/observer.lua').read_text() + (ROOT/'solo/trip.lua').read_text()


def stage(destination):
    """Create only the standalone CET entry point in an empty staging tree."""
    dest = Path(destination).absolute()
    if dest.resolve() != dest or dest.exists() and any(dest.iterdir()):
        raise ValueError('choose a new or empty staging directory, without symlinks')
    target = dest / MOD / 'init.lua'
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open('x', encoding='utf8') as stream:
        stream.write(render())
    return target


HOST = {
    'independent': 'transport drive pad terminal_brake slide powerslide manoeuvres pilot lattice network terminal corridor sweep traffic surface path',
    'solo': 'engine alternates departure routes style pursuit intent reversal scene performance course',
}


def package(directory=ROOT/'dist'):
    import hashlib
    import zipfile
    directory.mkdir(parents=True, exist_ok=True)
    output = directory/f'{PRODUCT}-{VERSION}.zip'
    files = {MOD+'/init.lua':render().encode()}
    base = f'{PRODUCT}/'
    for filename in ('LICENSE', 'README.md', 'CHANGELOG.md', 'launch.py', 'standby.py', 'host.example.toml'):
        files[base+filename] = (ROOT/filename).read_bytes()
    for folder, modules in HOST.items():
        for name in modules.split():
            path = f'{folder}/{name}.py'
            files[base+path] = (ROOT/path).read_bytes()
    with zipfile.ZipFile(output,'w') as archive:
        for name,data in sorted(files.items()):
            entry = zipfile.ZipInfo(name)
            entry.external_attr = 0o100644 << 16
            archive.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)
    digest = hashlib.sha256(output.read_bytes()).hexdigest()
    output.with_suffix('.zip.sha256').write_text(f'{digest}  {output.name}\n')
    return output


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',type=Path,help='create just the CET tree under an empty directory')
    args = parser.parse_args()
    print(stage(args.stage) if args.stage else package())
