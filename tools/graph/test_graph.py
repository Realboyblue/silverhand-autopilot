"""All fixtures generated from scratch in a disposable local directory."""
from hashlib import sha1
import json
from pathlib import Path
from struct import pack, error
import tempfile
import unittest
from unittest.mock import patch
import graph


def properties(*pairs):
    return b'\0'+b''.join(pack('<HHI',key,0,len(data)+4)+data for key,data in pairs)+b'\0\0'


def record(suffix,body):
    names=['','worldTrafficPersistent'+suffix+'Resource','data','lanes','flags','width','length','neighborGroupIndex','isReversed']
    names='\0'.join(names).encode()+b'\0'
    header=bytearray(124)
    header[:8]=b'CR2W\xc3\0\0\0'
    header[40:48]=pack('<II',124,len(names))
    header[88:96]=pack('<II',100,1)
    header[108:116]=pack('<II',len(body),124+len(names))
    return bytes(header)+names+body


def synthetic(incoming=0,length=10):
    flags=(17,689,145)
    rows=pack('<I',len(flags))
    for f in flags:
        rows+=properties((4,pack('<H',f)),(5,pack('<f',5)),(6,pack('<f',length)),
                         (7,pack('<H',4)),(8,b'\1'))
    meta=record('',properties((2,properties((3,rows)))))
    links=points=properties()+pack('<I',3)
    for i in range(3):
        links+=pack('<HB',i,int(i==0))
        if i==0: links+=pack('<HBBff',1,255,0,10.,0.)
        links+=pack('<B',int(i==1))
        if i==1: links+=pack('<H',incoming)
        points+=pack('<HBffffffB',i,2,10*i,0,0,10*i+10,0,0,0)
    return meta,record('LaneConnections',links),record('LanePolygon',points)


class Synthetic(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.output=self.root/'lanes.json'
        self.parts=synthetic()
        self.ids=tuple(sha1(part).hexdigest() for part in self.parts)
        self.paths=[self.root/('all.'+ext) for ext in graph.TYPES]
        for p,data in zip(self.paths,self.parts):
            p.write_bytes(data)

    def fixture_ids(self):
        return patch.dict(graph.COOKS,{graph.WORLDS['ep1']:self.ids})

    def test_schema_order_and_station(self):
        with self.fixture_ids():
            self.assertEqual(graph.generate(self.root,self.output,'ep1'),2)
        obj=json.loads(self.output.read_text())
        self.assertEqual(obj['source'],graph.WORLDS['ep1'])
        a,b=obj['lanes']
        self.assertEqual(a['exits'],[[1,255,0,10.,0.]])
        self.assertEqual(b['incoming'],[0])
        self.assertTrue(a['reversed'])
        self.assertEqual(a['points'],[[0,0,0],[10,0,0]])
        self.assertEqual(a['group'],4)

    def test_filters(self):
        for flags,expected in [({'connectors':False},[0]),({'connectors':True},[0,1]),
                               ({'connectors':True,'access':True},[0,1,2])]:
            self.assertEqual([r['id'] for r in graph.read(*self.parts,**flags)],expected)
        for bad in (8,256,2048,8192,32768):
            self.assertFalse(graph.eligible(689|bad,True,True))

    def test_refuse_unverified_and_mismatched(self):
        for world in ('base','ep1'):
            with self.assertRaisesRegex(ValueError,'does not match'):
                graph.generate(self.root,self.output,world)
        with self.fixture_ids():
            self.paths[2].write_bytes(self.parts[2]+b'x')
            with self.assertRaisesRegex(ValueError,'does not match'):
                graph.generate(self.root,self.output,'ep1')
        self.assertFalse(self.output.exists())

    def test_missing_and_existing(self):
        with self.fixture_ids():
            self.output.write_text('keep')
            with self.assertRaises(FileExistsError):
                graph.generate(self.root,self.output,'ep1')
            self.paths[0].unlink()
            with self.assertRaises(FileNotFoundError):
                graph.generate(self.root,self.output,'ep1')
            self.assertEqual(self.output.read_text(),'keep')

    def test_nonreciprocal_length_and_truncation(self):
        for parts in (synthetic(incoming=2),synthetic(length=9),(*self.parts[:2],self.parts[2][:-1])):
            with self.assertRaises((ValueError,error)):
                list(graph.read(*parts,connectors=True))


if __name__=='__main__': unittest.main()
