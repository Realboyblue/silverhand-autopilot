"""Grade continuity and production Hoon behaviour on clear sloping bends."""
from dataclasses import replace
import math
import unittest
from test_slide import prepared, step, Slide
from test_slide import Case,Scene,Network,start,_arc,_strip,run
def graded(side,grade):
    bend=[(100+0j,1.)]
    _arc(bend,side*1.5,32)
    p,f=bend[-1]
    pin=p+70*f
    lanes=[_strip(1,[(-25,1),bend[0]],12),_strip(2,bend,12),
           _strip(3,[bend[-1],(pin+28*f,f)],12)]
    for lane in lanes:
        for pt in lane['points']:
            pt[2]=grade*(pt[0]+side*pt[1])
    goal_z=grade*(pin.real+side*pin.imag)
    return Case(0,'turn',start(0j,0.,1+0j,pin,goal_z),[],Scene(Network(lanes)),False,'',(1,2,3),'fixture')


class GradeTest(unittest.TestCase):
    def test_grade_is_one_consistent_proof(self):
        for veto in ('none','johnny','pitch','gap','ledge','missing','stale','actor','static','crest'):
            with self.subTest(veto=veto):
                p,s=prepared()
                p.slide=Slide()
                s=replace(s,fz=.021)
                p.road.deck=[.021*(j-p.i) for j in range(141)]
                for j,row in p.c.rows.items():
                    row.ground=[(p.road.deck[j],0.)]*9
                if veto=='johnny': p.profile=replace(p.profile,cruise=29)
                if veto=='pitch': s=replace(s,fz=0.)
                if veto=='gap': del p.c.rows[45]
                if veto=='ledge': p.c.rows[45].ground=[(.3,0.)]*9
                if veto=='missing': p.c.rows[69].ground[5]=(-999,0.)
                if veto=='stale': p.c.rows[45].stamp=0.
                if veto=='actor': p.c.world.tracks[1]=object()
                if veto=='static': p.c.hits[1]=object()
                if veto=='crest': p.road.deck[48]+=.19
                self.assertEqual(step(p,s)[1],veto=='none')

    def test_graded_bends(self):
        for side,grade in ((1,.021),(-1,-.021)):
            trial=[]
            result=run(graded(side,grade),'full',trace=trial,hoon=True)
            self.assertTrue(result['arrived'])
            self.assertFalse(result['collision'])
            pulse=[i for i,x in enumerate(trial) if x[8] and x[4]>8]
            self.assertGreater(len(pulse),1)
            self.assertEqual(pulse,list(range(min(pulse),max(pulse)+1)))
            self.assertTrue(all(trial[i][6:9]==(0,0,1) for i in pulse))
            self.assertLess(trial[max(pulse)+1][0]-trial[min(pulse)][0],.38)
            slip=[abs(float(x[-1].split(',')[5])) for x in trial if len(x[-1].split(','))>6]
            self.assertTrue(3.5<math.degrees(max(slip))<10)
            self.assertLess(slip[-1],.04)
