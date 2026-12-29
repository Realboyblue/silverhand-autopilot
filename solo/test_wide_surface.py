"""Full Send terrain tests through the ordinary observer strip protocol."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from bends import start
from corridor import Corridor, Row
from network import reference
from sensors import Sensor


def measured(side,lip=.195,rough=False,fine=False):
    road=reference([(0j,0.,1),(180+0j,0.,1)],180,37)
    road.opposing={-1:[],1:[]}
    c=Corridor(road,road.end)
    c.flat_out=c.full_send_car=True
    c.refine=fine
    def sample(p):
        if p.imag*side<=2.41:
            return 0.,0.
        if rough:
            ridge=round(abs(p.imag)*2)%2
            return lip+.024*ridge,.20 if ridge else -.20
        return lip,0.
    def strip(q,f,z):
        return [sample(q+1.6j*f*i) for i in range(-4,5)]
    sensor=Sensor(SimpleNamespace(strip=strip,ground=lambda p,z:sample(p)[0]),[])
    c.sensor=sensor
    c.token=sensor.token
    s=replace(start(0j,0.,1+0j,180+0j,0.),vx=5.,gear=1)
    c.ask(s,0)
    for seq in range(1,7 if fine else 6):
        s=replace(s,seq=seq,t=seq/30)
        sensor.observe(s)
        c.world.refresh(s,sensor.world)
    if not c.accept(s,sensor.road):
        raise AssertionError('expected complete scan')
    return c,s


class WideSurface(unittest.TestCase):
    def test_recover_from_occupied_bevel(self):
        from lattice import Curve
        from test_full_send import setup
        # ret86hill measured a 20 cm rise over a 60 cm bevel.
        # The outer corner overhangs the flat deck when at rest.
        for side in (-1,1):
            for veto in ('','precision','bike','hole','step','cliff','outward',
                         'old','fast','air','terminal','unseen','wall'):
                with self.subTest(side=side,veto=veto):
                    p,s=setup(22 if veto=='precision' else 37,speed=0.)
                    c=p.c
                    c.world.tracks.clear()
                    if veto=='bike': c.full_send_car=False
                    e=side*1.87
                    s=replace(s,y=e,air=int(veto=='air'),vx=8. if veto=='fast' else 0.)
                    row=Row(2,s.t,[(0.,0.)]*72)
                    for k in range(1,7):
                        row.ground[32+side*(14+k)]=min(.20,k*.066),side*.33 if k<=3 else 0.
                    if veto=='hole': row.ground[32+side*15]=(-999.,0.)
                    if veto=='step': row.ground[32+side*15]=(.20,0.)
                    if veto=='wall': row.ground[32+side*15]=(.06,side*.68)
                    if veto=='cliff': row.ground[32+side*15]=(-.06,-side*.33)
                    if veto=='unseen': c.world.stamp-=.4
                    if veto=='terminal': c.end=15
                    c.rows[2]=row
                    bands=[(2,[(-2.8,2.8,0.)],.51 if veto=='old' else .1)]
                    bands.extend((j,[(-3.6,3.6,0.)],.1) for j in range(5,40,3))
                    goal=3.65*side if veto=='outward' else 0.
                    curve=Curve(0,e,.033*side,goal,14.,0.)
                    opt=p.assess(s,0,e,curve,bands,[()] * 8)
                    if veto:
                        self.assertEqual((opt.reason,opt.room),('edge',0.))
                    else:
                        self.assertGreater(opt.room,20)
                        self.assertTrue(0<opt.limit<=4.)

    def test_both_sides_raised_and_rough(self):
        for side in (-1,1):
            for fine in (True,False):
                for height,rough in ((.195,False),(.14,True),(.04,True)):
                    c,s=measured(side,height,rough,fine)
                    bands=c.sections(s,0,0.)
                    c.full_send_car=False
                    base=c.sections(s,0,0.)
                    self.assertEqual(bands[3:],base[3:])
                    for x,y in zip(bands[:3],base[:3]):
                        index=1 if side<0 else 2
                        self.assertEqual(x[3:],y[3:])
                        self.assertEqual(x[3-index],y[3-index])
                        self.assertGreater(side*x[index],side*y[index]+1.)
                        self.assertLessEqual(side*x[index],5.6)

    def test_veto(self):
        for side in (-1,1):
            for defect in ('hole','median','slope','wall','cliff','post','person','opposite',
                           'gap','fork','fast','late','old','unpaired','terminal','air','parking'):
                c,s=measured(side)
                k=1 if side<0 else -2
                row=c.rows[5]
                if defect=='hole': row.ground[k]=(-999.,0.)
                if defect=='median': row.ground[0 if side<0 else -1]=(0.,0.)
                if defect=='slope': row.ground[k]=(.195,.4)
                if defect=='wall': row.ground[k]=(1.,0.)
                if defect=='cliff': row.ground[k]=(-1.,0.)
                if defect=='post': c.hits[1]=(4+3j*side,s.t,0.)
                if defect=='person': c.world.tracks[1]=SimpleNamespace(pos=10+4j*side)
                if defect=='opposite': c.road.opposing[side]=[10]
                if defect=='gap': c.world.gaps[side]=0
                if defect=='fork': c.road.junction[0]=12
                if defect=='fast': s=replace(s,vx=7.)
                if defect=='late': c.world.stamp=s.t-.2
                if defect=='old': row.stamp=s.t-.42
                if defect=='unpaired': c.rows.pop(5)
                if defect=='terminal': c.end=20
                if defect=='air': s=replace(s,air=1)
                if defect=='parking': c.parking=True
                result=c.sections(s,0,0.,branches=True)
                c.full_send_car=False
                self.assertEqual(result,c.sections(s,0,0.,branches=True),defect)


class OpposingChords(unittest.TestCase):
    def survey(self,*,speed=6,full=True,opposing=True,hole=False):
        from cmath import exp
        from sensors import Body
        path=[(0j,0.,1),(80+0j,0.,1)]
        for n in range(1,24):
            path.append((path[-1][0]+exp(.052j*n),0.,1))
        path.append((path[-1][0]+exp(.052j*23)*300,0.,1))
        r=reference(path,path[-1][0],37)
        r.opposing={1:[0,12,24] if opposing else []}
        c=Corridor(r,r.end)
        c.flat_out=c.full_send_car=c.sprint=full
        def strip(q,f,z):
            row=[(0.,0.)]*9
            if hole and abs(q-r.p[86])<.1:
                row[6]=(-997.,0.)
            return row
        sensor=Sensor(SimpleNamespace(ground=lambda p,z:0.,strip=strip),
                      [Body(1,43+0j,1,.42,speed,velocity=complex(speed,0))])
        sensor.passing_survey=full
        c.sensor=sensor
        c.token=sensor.token
        requests=[]
        observed=[]
        for n in range(1,14):
            s=replace(start(0j,0.,1+0j,path[-1][0],0.),seq=n,t=n/30,vx=14.)
            sensor.observe(s)
            c.world.refresh(s,sensor.world)
            c.ask(s,0)
            if sensor.pending:
                requests.append(sensor.pending[3:-1:5])
            if n%4==1:
                observed.append(c.world.arc)
        return requests,observed

    def test_turn_uses_same_budget_and_needs_fresh_pair(self):
        moving,observed=self.survey()
        parked,blind=self.survey(speed=0)
        self.assertEqual(len(moving),len(parked))
        self.assertEqual(len(moving[0]),29)
        self.assertEqual(moving[0][:10],parked[0][:10])
        self.assertEqual([i for i in moving[0] if i in parked[0]],
                         [i for i in parked[0] if i<=moving[0][-1]])
        self.assertIsNone(blind[-1])
        self.assertEqual(observed[-2],(1,moving[-1][-1],0))
        self.assertEqual(observed[-1],(1,moving[-1][-1],moving[-1][-1]))
        self.assertGreater(observed[-1][-1],180)

    def test_no_extension_or_clearance_by_assumption(self):
        for opts in ({'full':False},{'opposing':False}):
            requests,observed=self.survey(**opts)
            self.assertEqual(len(requests[0]),15)
            self.assertIsNone(observed[-1])
        self.assertIsNone(self.survey(hole=True)[1][-1])
