"""Independent checks of the post-contact observer. No planner or scoring hooks."""
from types import SimpleNamespace
import unittest

from pass_monitor import PassMonitor


def frame(t,x,y=0,f=1):
    return SimpleNamespace(t=t,x=x,y=y,z=.42,fx=f.real,fy=f.imag)


def actor(x,y=0,*,key=1,f=1,kind=0,visible=True,z=.42):
    return SimpleNamespace(key=key,p=complex(x,y),f=f,kind=kind,visible=visible,
                           z=z,wide=.99,half=2.35)


class PassTests(unittest.TestCase):
    def test_consecutive_pass_with_late_third_lead(self):
        monitor=PassMonitor()
        for j in range(151):
            t=j*.1
            bodies=[actor(20+40*k+4*t,key=k+1) for k in range(3)]
            # Side traffic is never an original lead, including when the
            # passing car moves laterally toward the adjacent lane.
            bodies.append(actor(16+4*t,-4.7,key=4))
            monitor.update(frame(t,12*t,min(3.8,t*2.4)),bodies)
        self.assertEqual(monitor.moving,{1,2,3})
        self.assertEqual(monitor.stopped|monitor.slow,set())

    def trial(self,velocity=4,*,width=3.5,bike=False,frames=30,modify=None):
        monitor=PassMonitor(bike)
        for j in range(frames):
            t=j*.1
            car=actor(14+t*velocity)
            ego=frame(t,14*t,width*min(t,1))
            if modify:
                modify(j,ego,car)
            monitor.update(ego,[car])
        return monitor

    def test_moving_stopped_and_slow_are_distinct(self):
        self.assertEqual(self.trial().moving,{1})
        self.assertEqual(self.trial(0).stopped,{1})
        self.assertEqual(self.trial(1.2).slow,{1})
        self.assertEqual(self.trial(2.).slow,{1})
        # One high velocity sample cannot promote a stopped bypass.
        def jump(j,ego,b):
            if j>=10:
                b.p+=.35
        self.assertFalse(self.trial(0,modify=jump).moving)

    def test_no_credit_for_side_reverse_or_hidden_actors(self):
        def turn(j,ego,b):
            if j>10:
                ego.fx=-1
        for modify in (turn,lambda j,e,b:setattr(b,'kind',1),
                       lambda j,e,b:setattr(b,'visible',j!=13),
                       lambda j,e,b:setattr(b,'p',b.p+4.7j),
                       lambda j,e,b:setattr(b,'f',-1),
                       lambda j,e,b:setattr(b,'f',1j),
                       lambda j,e,b:setattr(b,'z',5),
                       lambda j,e,b:setattr(b,'key',2 if j>13 else 1)):
            m=self.trial(modify=modify)
            self.assertFalse(m.moving|m.stopped|m.slow)
        self.assertFalse(self.trial(-3).moving)

    def test_clearance_and_rear_confirmation(self):
        self.assertFalse(self.trial(frames=18).moving)
        self.assertFalse(self.trial(width=1.9).moving)
        self.assertEqual(self.trial(width=1.9,bike=True).moving,{1})
        def remerge(j,ego,b):
            if j==16:
                ego.y=1.
        self.assertFalse(self.trial(modify=remerge).moving)

    def test_long_frame_and_no_repeated_credit(self):
        m=PassMonitor()
        for k in range(2):
            for j in range(12):
                dt=j*.164
                speed=5 if k==0 else 0
                m.update(frame(2*k+dt,32*dt,min(3.5,8*dt)),[actor(20+dt*speed)])
        self.assertEqual(m.moving,{1})
        self.assertFalse(m.stopped|m.slow)

    def test_no_transfer_across_missing_frames(self):
        m=PassMonitor()
        m.update(frame(0,0),[actor(10)])
        m.update(frame(.8,16,4),[actor(14)])
        m.update(frame(.95,22,4),[actor(14.75)])
        self.assertFalse(m.moving|m.stopped|m.slow)
