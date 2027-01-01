"""Local graph coverage through a junction with a pinched inside edge."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from alternates import connected_exit, _JoinDeck
from routes import link_merges
from scene import Scene
from test_route_retry import Network, pose, street


def junction(gap=0., lift=0.):
    def ribbon(row,left,right):
        row['polygon']=[[x,y] for x,y in left+right[::-1]]
        row['group']=10
        return row

    # The left edge of one polygon advances by only 2 cm where its
    # centreline rises 8 cm over a metre. Its projected face is steep.
    bend=ribbon(street(2,[0,22,23,23.4+.46j],incoming=[1],outgoing=[3],flags=49),
                [(0,2.5),(22,2.5),(22.02,2.5),(23.4,2.96)],
                [(0,-2.5),(22,-2.5),(23,-2.5),(23.4,-2.04)])
    bend['points'][2][2]+=.08
    end=23.7-gap
    other=ribbon(street(5,[15+.46j,end+.46j],outgoing=[3],flags=49),
                 [(15,2.96),(end,2.96)],[(15,-2.04),(end,-2.04)])
    for p in other['points']:
        p[2]+=lift
    target=ribbon(street(3,[23.7+.46j,110+.46j],incoming=[2,5],outgoing=[4]),
                  [(23.7,2.96),(110,2.96)],[(23.7,-2.04),(110,-2.04)])
    net=Network([street(1,[-90,0],outgoing=[2]),bend,target,other,
                 street(4,[110+.46j,250+.46j],incoming=[3])])
    link_merges(net)
    s=pose(-70,1,220+.46j)
    result=(SimpleNamespace(end=1800,goal=complex(s.gx,s.gy)),
            dict(parts=[(4,0.,110.)],miss=0.,access=False,stop_bound=None,kerb_bound=None))
    return net,s,result


class ContinuousDeck(TestCase):
    def test_overlapping_link_is_support_only(self):
        net,s,result=junction()
        deck=_JoinDeck(net,net.lanes[2],net.lanes[3])
        self.assertTrue(deck.folded)
        self.assertEqual(Scene(net).ground(22.005+0j,7.02),-998.)
        for offset in (0.,-.3,.2,.46):
            s.x=-70+offset
            road,plan=connected_exit(net,s,result)
            self.assertEqual([i for i,a,b in plan['parts']],[1,2,3,4])
            self.assertEqual(road.goal,result[0].goal)
        self.assertFalse(net.next[2])
        self.assertEqual(Scene(net).ground(22.005+0j,7.02),-998.)

    def test_missing_surface_still_rejects_the_shortcut(self):
        net,s,result=junction()
        with patch.object(Scene,"ground",return_value=-999.):
            self.assertIsNone(connected_exit(net,s,result))

    def test_small_crack_deck_change_and_unrelated_surfaces_fail(self):
        for case in ('crack','deck','group','link','edge','missing'):
            net,s,result=junction(gap=.004 if case=='crack' else 0.,
                                  lift=.2 if case=='deck' else 0.)
            if case=='group':net.lanes[5].group+=1
            if case=='link':net.prev[3].clear()
            if case=='edge':net.lanes[5].polygon[1][1]=1.
            if case=='missing':net.lanes[5].polygon=None
            self.assertIsNone(connected_exit(net,s,result),case)
