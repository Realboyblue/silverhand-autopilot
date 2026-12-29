"""Convert three locally supplied, decoded 2.51 traffic records to a private lane graph.

Reader, lane filters and record generation adapted from Realboyblue's
independent/road_resource.py at RoadPilot 8aacabc. See README for provenance.
No archive reader, decompressor, executable invocation, game interaction or download.
"""
import argparse
from hashlib import sha1
import json
from math import dist, isfinite
from pathlib import Path
import struct
import os
import stat

# The three records must come from the same world cook. Never mix DLC indices.
COOKS = {
    "ep1_1_nightcity.archive": (
        "c558600bbb2fa9c0e1694c05d9c00e2ca840989e",
        "b2ae510e5adc662bca905a16dbaf3d2ff646446a",
        "ca401532429f6bdf0d795c235dc4474b9e1a1eed"),
    "basegame_3_nightcity.archive": (
        "36e061c97ee3eab4895aa109d63877d58e2bb649",
        "1b616c5a1eb0996f83ceb22dc63d252b059753c0",
        "3b78b607993a360160d90b6cb08757dc0f538d64"),
}
TYPES = ('traffic_persistent', 'lane_connections', 'lane_polygons')


def require(ok):
    if not ok:
        raise ValueError("unexpected traffic resource layout or version")


class Reader:
    def __init__(self, data, suffix):
        self.data = data
        require(data[:8] == b'CR2W\xc3\0\0\0')
        self.pos = 40
        start, size = self.take('II')
        self.names = data[start:start+size].split(b'\0')
        require(self.names[1] == ('worldTrafficPersistent'+suffix+'Resource').encode())
        self.pos = 88
        exports, n = self.take('II')
        require(n == 1)
        self.pos = exports+8
        length, start = self.take('II')
        require(start+length == len(data))
        self.pos = start

    def take(self, fmt):
        record = struct.unpack_from('<'+fmt, self.data, self.pos)
        self.pos += struct.calcsize('<'+fmt)
        return record[0] if len(record) == 1 else record

    def fields(self):
        require(self.take('B') == 0)
        result = {}
        while name := self.take('H'):
            _, size = self.take('HI')
            end = self.pos+size-4
            require(self.pos <= end <= len(self.data))
            result[self.names[name]] = (self.pos, end)
            self.pos = end
        return result

    def count(self):
        # Positive RED signed VLQ, six payload bits then seven.
        a = self.take('B')
        require(a < 128)
        if a < 64:
            return a
        b = self.take('B')
        require(b < 128)
        return a-64 + 64*b

    def metadata(self):
        self.pos = self.fields()[b'data'][0]
        self.pos, end = self.fields()[b'lanes']
        n = self.take('I')
        require(0 < n < 65536)
        for _ in range(n):
            fields = self.fields()
            def value(name, fmt):
                if name not in fields:
                    return 0
                a, b = fields[name]
                return struct.unpack('<'+fmt, self.data[a:b])[0]
            yield (value(b'flags', 'H'), value(b'width', 'f'), value(b'length', 'f'),
                   value(b'neighborGroupIndex', 'H'), value(b'isReversed', 'B'))
        require(self.pos == end)

    def appendix(self, n, fmt, other):
        self.fields()
        require(self.take('I') == n)
        rows = {}
        for _ in range(n):
            k = self.take('H')
            require(k < n and k not in rows)
            first = [self.take(fmt) for _ in range(self.count())]
            second = [self.take(other) for _ in range(self.count())]
            rows[k] = first, second
        require(self.pos == len(self.data))
        return rows


def eligible(flags, connectors, access=False):
    # An ordinary road spline with ambient traffic switched off. Retain
    # only the exact flag set, never a blockade or NoAIDriving record.
    if access and flags == (1 | 16 | 128):
        return True
    if not flags & 16 or flags & (8 | 256 | 8192):
        return False
    if flags & (128 | 512):
        # GPS-only, spline-derived intersection. Never admit arbitrary
        # disabled lanes, blockades or lanes excluded from autonomous use.
        required = 1 | 32 | 512
        return connectors and flags & required == required and not flags & (2048 | 32768)
    return True


def read(meta, connections, polygons, connectors=False, access=False):
    rows = list(Reader(meta, '').metadata())
    n = len(rows)
    links = Reader(connections, 'LaneConnections').appendix(n, 'HBBff', 'H')
    shapes = Reader(polygons, 'LanePolygon').appendix(n, 'fff', 'ff')
    for i, (flags, width, length, group, reversed_flag) in enumerate(rows):
        points, polygon = shapes[i]
        out, incoming = links[i]
        require(all(j < n and i in links[j][1] for j, *_ in out))
        # RED4ext TrafficLanePersistentFlags. Optional GPS-only intersection records.
        if not eligible(flags,connectors,access):
            continue
        require(0 < width < 30 and isfinite(length) and len(points) >= 2)
        require(abs(sum(map(dist, points, points[1:]))-length) < .01)
        yield dict(id=i, flags=flags, width=width, group=group, reversed=reversed_flag,
                   points=points, polygon=polygon, exits=out, incoming=incoming)


WORLDS={'ep1':'ep1_1_nightcity.archive','base':'basegame_3_nightcity.archive'}


def checked_record(path, expected):
    info=path.stat()
    if not stat.S_ISREG(info.st_mode) or not 0<info.st_size<16<<20:
        raise ValueError(f'{path.name} must be a single decoded record under 16 MiB')
    with path.open('rb') as f:
        data=f.read(16<<20)
    # Historical format identifiers. These only identify a known resource version.
    if len(data)!=info.st_size or sha1(data).hexdigest()!=expected:
        raise ValueError(f'{path.name} does not match the selected 2.51 world')
    return data


def generate(folder,output,world,*,connectors=True,access=False):
    source=WORLDS[world]
    records=[checked_record(folder/('all.'+ext),digest)
             for ext,digest in zip(TYPES,COOKS[source],strict=True)]
    lanes=list(read(*records,connectors=connectors,access=access))
    if not lanes:
        raise ValueError('no usable lanes')
    payload=json.dumps(dict(source=source,lanes=lanes),allow_nan=False,separators=(',',':'))
    with output.open('x',encoding='utf8') as f:
        f.write(payload)
    return len(lanes)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path,help='local directory with the three decoded records')
    parser.add_argument('--world',choices=WORLDS,required=True)
    parser.add_argument('--out',type=Path,default=Path('lanes.json'))
    parser.add_argument('--traffic-only',action='store_true',help='omit GPS-only junction connectors')
    parser.add_argument('--access',action='store_true',help='also include destination-only access roads')
    args=parser.parse_args()
    os.umask(0o077)
    try:
        count=generate(args.folder,args.out,args.world,connectors=not args.traffic_only,access=args.access)
    except (OSError,ValueError,IndexError,KeyError,struct.error) as exc:
        parser.error(str(exc))
    print(f'Created {args.out} with {count} lanes')


if __name__=='__main__':
    main()
