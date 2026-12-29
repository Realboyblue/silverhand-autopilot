"""Exercise Planner.plan. The shifted pose is an observation in a separate
frame, not a claim that the simulation can produce a bumper impulse.
"""
from dataclasses import replace
import unittest
from corridor import Row
from test_full_send import setup


def stopped(mode=37):
    p,s=setup(mode,speed=0)
    s=replace(s,x=30.)
    c=p.c
    c.road.opposing={}
    c.world.origin=30
    target=c.world.tracks['car']
    target.pos=35.45+1.75j
    target.still_s=3.
    c.rear_pose=30,1
    c.rear={d:Row(d,s.t,[(0,0)]*18) for d in (1,3,5)}
    return p,s,target


class Nudge(unittest.TestCase):
    def test_ordinary_car_then_remeasure_before_retreat(self):
        p,s,car=stopped()
        old=car.pos
        opt=p.plan(s,30,0.,0.,0.)
        self.assertEqual((opt.reason,opt.curve.goal,opt.limit),('squeeze',0.,.8))
        self.assertEqual(car.pos,old)
        self.assertEqual(p.c.world.tracks,{'car':car})
        self.assertIsNone(p.successor(s,30,30.65,1.,2.5))
        car.pos+=1.5
        opt=p.plan(s,30,0.,0.,0.)
        self.assertEqual(opt.limit,0.)
        # The same retreat can now provide a swept pass. The pilot must
        # independently recheck its rear observations before backing.
        exit_line=p.successor(s,30,30.65,1.,2.5)
        self.assertGreater(exit_line.room,22)
        self.assertLess(exit_line.curve.goal,0)

    def test_protected_and_unsupported_targets(self):
        for case in ('precision','johnny','bike','unknown','ped','police','short','moving',
                     'stale','missing','traffic','post','no_exit','reverse','grade','edge',
                     'opposing','fork','damage','pitch','air','too_fast','crossing'):
            with self.subTest(case=case):
                p,s,car=stopped({'precision':22,'johnny':29}.get(case,37))
                c,w=p.c,p.c.world
                if case=='bike':p.wide=.62
                if case=='unknown':car.ordinary_car=False
                if case=='ped':car.pedestrian=True
                if case=='police':car.police=True
                if case=='short':car.still_s=1.
                if case=='moving':car.velocity=.1
                if case=='stale':w.stamp-=.2
                if case=='missing':w.observed.clear()
                if case=='traffic':
                    w.tracks['other']=replace(car,pos=46+0j)
                    w.observed.add('other')
                if case=='post':c.hits[1]=(41+1j,s.t,s.z)
                if case=='no_exit':car.pos=35.45
                if case=='reverse':c.rear.clear()
                if case=='grade':c.rows[38].ground[:]=[(.24,0)]*9
                if case=='edge':c.rows[38].ground[5:]=[(-999,0)]*4
                if case=='opposing':c.road.opposing={1:[39]}
                if case=='fork':c.road.junction[30]=21
                if case=='damage':s=replace(s,hp=20.)
                if case=='pitch':s=replace(s,fz=.05)
                if case=='air':s=replace(s,air=1)
                if case=='too_fast':s=replace(s,vx=.5)
                if case=='crossing':car.heading=1j
                self.assertNotEqual(p.plan(s,30,0.,0.,0.).reason,'squeeze')

    def test_renewal_stops_on_loss_or_motion(self):
        for case in ('fresh','stale','gone','swapped','moved','damage','expired','surge','distance'):
            with self.subTest(case=case):
                p,s,car=stopped()
                w=p.c.world
                self.assertEqual(p.plan(s,30,0.,0.,0.).reason,'squeeze')
                s=replace(s,t=1.1,seq=17,vx=.4,x=30.02)
                w.stamp=car.stamp=s.t
                w.seq=s.seq
                if case=='stale':w.stamp-=.3
                if case=='gone':w.observed.clear();w.tracks.clear()
                if case=='swapped':w.tracks={'new':car};w.observed={'new'}
                if case=='moved':car.pos+=.1
                if case=='damage':s=replace(s,hp=99.)
                if case=='expired':
                    s=replace(s,t=2.5)
                    w.stamp=car.stamp=s.t
                    for row in p.c.rows.values():
                        row.stamp=s.t
                if case=='surge':s=replace(s,vx=1.3)
                if case=='distance':s=replace(s,x=30.68)
                opt=p.plan(s,30,0.,0.,0.)
                self.assertEqual(opt.limit,.8 if case=='fresh' else 0.)
