"""A surveyed departure can use the same proven terminal as a direct launch."""
from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from test_route_retry import pose, street
from departure import Disconnected, ENTRY_TOLERANCE, exits
from network import Network
from routes import select


def pair(side=1,spur=False):
    rows=[]
    for i in (0,1):
        y=5*i*side
        points=[complex(x,y) for x in ((140,0) if i else (0,140))]
        row=street(i,points,flags=145 if spur else 17)
        row['group']=88
        if not spur:
            lo,hi=y-2.5*side,y+2.5*side
            row['polygon']=[[0,lo],[140,lo],[140,hi],[0,hi]]
        rows.append(row)
    return rows


class PairedDeparture(TestCase):
    def test_each_stationary_port_has_the_same_directed_precision_stop(self):
        for side in (-1,1):
            for spur in (False,True):
                with self.subTest(side=side,spur=spur):
                    net=Network(pair(side,spur))
                    pin=100+side*5j
                    # The inbound lane alone is within the 14m search area.
                    parked=pose(20-side*11j,-1,pin)
                    with patch.object(net,'search',wraps=net.search) as search:
                        ports=exits(net,parked)
                        self.assertEqual(search.call_count,2)
                    self.assertTrue(ports)
                    for p,f,key in ports:
                        self.assertEqual((key,f),(0,1))
                        road,plan=select(net,pose(p,f,pin),22)
                        self.assertEqual(set(road.ids),{0})
                        self.assertEqual(road.stop_bound,1.25)
                        self.assertEqual(road.goal,pin)
                        self.assertEqual(plan['pin'],[100,side*5,7])
                    with self.assertRaises(Disconnected):
                        exits(net,parked,required=0)

    def test_direct_ports_supersede_wider_fallback(self):
        rows=pair()
        rows[1]['incoming']=[2]
        rows.append(street(2,[-13j,160-13j,160+5j,140+5j],outgoing=[1]))
        onward={}
        ports=exits(Network(rows),pose(20-11j,1,100+5j),onward=onward)
        self.assertEqual({lane for _,_,lane in ports},{2})
        self.assertEqual(set(onward),{2})

    def test_keep_runway_and_require_a_proven_terminal(self):
        for spur,runway in ((True,5),(False,25)):
            net=Network(pair(spur=spur))
            ports=exits(net,pose(100-runway-2-11j,1,100+5j))
            self.assertTrue(all(p.real+ENTRY_TOLERANCE+runway<=100 for p,_,_ in ports))
        for spur,bad in ((True,dict(incoming=[4])),(False,dict(polygon=None)),
                         (False,dict(group=89)),(True,dict(points=[[140,5,7.4],[0,5,7.4]]))):
            rows=pair(spur=spur)
            rows[1].update(bad)
            with self.assertRaises(Disconnected):
                exits(Network(rows),pose(20-11j,1,100+5j))
        for miss,dz in ((5.1,0),(5.,.6)):
            s=pose(20-11j,1,100+miss*1j)
            s.gz+=dz
            with self.assertRaises(Disconnected):
                exits(Network(pair()),s)
