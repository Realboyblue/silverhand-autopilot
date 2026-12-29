import unittest
from dataclasses import replace
from types import SimpleNamespace
from build import render
from engine import owned, state, Recorder, turnaround
from surface import Surface


def sample():
    return state('10 2 car 3 .03 0 0 .38 0 0 0 1 0 0 100 0 0 1 1 0 380 4 0 0 10'.split())


class Solo(unittest.TestCase):
    def test_parallel_stop_uses_original_pin_in_both_directions(self):
        from pilot import parallel_stop_limit
        for f in (1,1j,-1,-1j):
            r=SimpleNamespace(goal=12+9j,f=[f])
            for side in (-1,1):
                p=r.goal+3.8j*side*f
                self.assertLess(parallel_stop_limit(r,p),2.)
                self.assertGreater(parallel_stop_limit(r,p-f),3.)
                self.assertEqual(parallel_stop_limit(r,p+.4*f),0.)

    def test_tapped_pin_cannot_become_roam_or_another_destination(self):
        from unittest.mock import patch
        from engine import execute
        req='key 2 10 car 29 0 1 1 4 0 0 key'.split()
        for v in (replace(sample(),gx=0),replace(sample(),gx=4.25),replace(sample(),gz=1)):
            with patch('engine.frame',return_value=v),patch('engine.tour') as tour:
                with self.assertRaisesRegex(ValueError,'destination changed'):
                    execute(None,req,None)
                tour.assert_not_called()

    def test_blank_frame_hitch_never_replays_or_retries_invalid_input(self):
        from unittest.mock import patch
        from engine import frame
        with patch('engine.time.monotonic',side_effect=[0,0,.129]), \
                patch('engine.read_frame',side_effect=[None,'fresh']), \
                patch('engine.state',return_value=sample()) as parse:
            self.assertEqual(frame(),sample())
            parse.assert_called_once_with('fresh')
        with patch('engine.time.monotonic',side_effect=[0,0,.16]), \
                patch('engine.read_frame',side_effect=[None,'late']):
            with self.assertRaisesRegex(ValueError,'no frame'):
                frame()
        with patch('engine.read_frame',side_effect=[None,ValueError('OFF'),'new']) as read:
            with self.assertRaisesRegex(ValueError,'OFF'):
                frame()
            self.assertEqual(read.call_count,2)

    def test_health_loss_requires_stable_motion_and_trip_budget(self):
        from engine import Trip
        from style import Profile
        start=replace(sample(),vx=12,hp=88.5)
        def trial(cruise):
            return Trip(None,Profile(cruise,False,True,True),None,None,None,None)
        def step(loss,**changes):
            return replace(start,hp=start.hp-loss,t=start.t+.04,**changes)
        for speed,limit in ((22,0.),(29,1.),(37,1.5)):
            self.assertTrue(trial(speed).mobile_after_damage(step(limit),start))
            self.assertFalse(trial(speed).mobile_after_damage(step(limit+.02),start))
        for bad in (step(.2,vx=8),step(.2,air=1),step(.2,vy=6),step(.2,vz=3),
                    step(.2,fx=0,fy=1),step(88.5),step(float('nan'))):
            self.assertFalse(trial(37).mobile_after_damage(bad,start))
        trip=trial(29)
        self.assertTrue(trip.mobile_after_damage(step(.7),start))
        self.assertTrue(trip.mobile_after_damage(replace(start,t=3.08),start))
        self.assertFalse(trip.mobile_after_damage(replace(start,t=3.12,hp=88.),start))

    def test_combat_loss_requires_exact_frame_and_stable_motion(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from engine import combat_loss, Trip
        from style import Profile
        start=replace(sample(),mass=1800,vx=8,hp=88.)
        now=replace(start,t=3.03,seq=11,hp=86.38,vx=8.055)
        def trip(speed=37,bike=False):
            t=Trip(None,Profile(speed,bike,True,True),None,None,None,None)
            t.combat_loss=combat_loss
            return t
        with TemporaryDirectory() as d, patch('engine.FRAME',Path(d)/'frame'):
            path=Path(d)/'combatLoss'
            for stale in ('','10 2 car 3.03 86.38 88 10','11 2 car 3.03 86.38 88 10',
                          '11 2 car 3.01 86.38 88 11','11 2 other 3.03 86.38 88 11'):
                path.write_text(stale)
                self.assertFalse(trip().mobile_after_damage(now,start))
            path.write_text('11 2 car 3.03 86.38 88 11')
            for speed in (29,37):
                t=trip(speed)
                self.assertTrue(t.mobile_after_damage(now,start))
                self.assertAlmostEqual(t.damage,1.62)
                self.assertTrue(t.mobile_after_damage(replace(now,t=3.06,seq=12),start))
            self.assertFalse(trip(22).mobile_after_damage(now,start))
            self.assertFalse(trip(37,True).mobile_after_damage(now,start))
            for change in (dict(vx=7),dict(vz=.5),dict(air=1),dict(vy=1)):
                self.assertFalse(trip().mobile_after_damage(replace(now,**change),start))

    def test_unsupported_destination_never_starts_departure(self):
        from engine import prepare, UnsupportedPin
        from network import Network
        from test_network import lane
        from style import Profile
        n=Network([lane(1,0,0,160)])
        for y,z in ((0,8.),(7.81,0)):
            s=replace(sample(),x=20,gx=120,gy=y,gz=z)
            with self.assertRaises(UnsupportedPin):
                prepare(n,s,Profile(29,False,True,True),self.fail,self.fail,self.fail)

    def test_off_lane_with_nearby_street_is_not_a_missing_deck(self):
        from engine import prepare, Disconnected
        from network import Network
        from test_network import lane
        from style import Profile
        n=Network([lane(1,0,0,160)])
        s=replace(sample(),x=20,y=10,gx=120,gy=5.2,gz=0)
        with self.assertRaises(Disconnected):
            prepare(n,s,Profile(29,False,True,True),self.fail,self.fail,self.fail)

    def test_opposing_turns_only_for_short_connections(self):
        from routes import linked_turns
        def lane(turn,flag):
            return SimpleNamespace(flags=flag,at=lambda u:(0,0,turn if u else 1))
        net=SimpleNamespace(lanes={1:lane(1j,32),2:lane(1,17),3:lane(-1j,32)})
        def links(gap):
            return list(linked_turns(net,[(1,0,24),(2,0,gap),(3,0,24)]))
        self.assertEqual(links(4),[1])
        self.assertFalse(links(15))
        net.lanes[3]=lane(1j,32)
        self.assertFalse(links(4))

    def test_detour_keeps_terminal_and_travel_budget(self):
        from routes import separate_turns
        from unittest.mock import patch
        road=SimpleNamespace(end=100,limit=[10]*100+[0])
        plan=dict(parts=[(1,0,20),(2,0,10)],junctions=[1,3],miss=1.,
                  access=False,kerb_bound=None,stop_bound=None)
        original=(road,plan)
        other=SimpleNamespace(end=101,limit=[10]*101+[0],ids=[3,2])
        spec=dict(plan,parts=[(3,0,20),plan['parts'][-1]],junctions=[3])
        def choose(**kwargs):
            alt=(other,dict(spec,**kwargs))
            with patch('routes.linked_turns',side_effect=[iter([1]),iter([])]), \
                    patch('routes.alternatives',return_value=iter([alt])):
                return separate_turns(None,None,29,1800,original)[0]
        self.assertIs(choose(),other)
        self.assertIs(choose(parts=[(3,0,20),(7,0,10)]),road)
        self.assertIs(choose(miss=2.),road)
        self.assertIs(choose(access=True),road)
        other.limit=[6]*101+[0]
        self.assertIs(choose(),road)

    def test_single_lane_hold_requires_fresh_stationary_traffic_beyond_fork(self):
        from engine import blocked_exit
        s=sample()
        road=SimpleNamespace(p=list(range(100)),f=[1]*100,deck=[0]*100,end=99,
            ids=[1]*32+[2]*15+[3]*53,junction=list(range(32,0,-1))+[0]*15+[99]*53)
        junction=SimpleNamespace(flags=49)
        net=SimpleNamespace(lanes={2:junction,4:junction},
            next={1:[(32,2,0),(32,4,0)]},matches=lambda *args:[])
        a=SimpleNamespace(pos=60+.1j,height=s.z,heading=1,velocity=0j,
                          stamp=s.t,police=False,pedestrian=False)
        w=SimpleNamespace(stamp=s.t,tracks={5:a},observed={5})
        pilot=SimpleNamespace(road=road,i=0,c=SimpleNamespace(world=w),
                              retreat=None,planner=SimpleNamespace(waiting={}))
        self.assertEqual(blocked_exit(net,pilot,s),(32,3))
        self.assertIsNone(blocked_exit(net,pilot,replace(s,t=s.t+.21)))
        for key,bad in dict(velocity=2,heading=-1,height=5,pos=20,
                            police=True,pedestrian=True,stamp=s.t-.1).items():
            w.tracks[5]=SimpleNamespace(**dict(vars(a),**{key:bad}))
            self.assertIsNone(blocked_exit(net,pilot,s),key)
        w.tracks[5]=a
        w.observed.clear()
        self.assertIsNone(blocked_exit(net,pilot,s))
        w.observed.add(5)
        net.matches=lambda *args:[SimpleNamespace(lane=8)]
        self.assertIsNone(blocked_exit(net,pilot,s))
        # Station 47 overlaps the fork, while 49 and onward are clear.
        # A vehicle straddling that seam cannot count again at station 49.
        net.matches=lambda p,*args:[SimpleNamespace(lane=2)] if p==47 else []
        w.tracks[6]=SimpleNamespace(**dict(vars(a),pos=48+.1j))
        w.observed.add(6)
        self.assertEqual(blocked_exit(net,pilot,s),(32,3))
        w.observed.remove(5)
        self.assertIsNone(blocked_exit(net,pilot,s))
        w.observed.add(5)
        w.tracks[5].velocity=1
        self.assertIsNone(blocked_exit(net,pilot,s))
        w.tracks[5].velocity=0
        # Three inbound turn arcs are not three independent ways out.
        net.matches=lambda *args:[SimpleNamespace(lane=k) for k in (3,2,5,6)]
        for k in (2,5,6):
            net.lanes[k]=junction
            net.next[k]=[(15,3,0)]
        self.assertEqual(blocked_exit(net,pilot,s),(32,3))
        net.next[6].append((15,7,0))
        self.assertIsNone(blocked_exit(net,pilot,s))
        net.next[6].pop()
        net.lanes[6]=SimpleNamespace(flags=17)
        self.assertIsNone(blocked_exit(net,pilot,s))
        net.matches=lambda *args:[]
        net.next[1].pop()
        self.assertIsNone(blocked_exit(net,pilot,s))

    def test_centre_response_excludes_manoeuvres(self):
        from pilot import lateral_gain
        def gain(bike=False,width=3.8,goal=0.,i=25,junction=50,e=.1,k=.04):
            road=SimpleNamespace(k=[k]*60,junction=[junction]*60)
            option=SimpleNamespace(width=width,curve=SimpleNamespace(goal=goal))
            return lateral_gain(SimpleNamespace(bike=bike),road,i,option,e)
        self.assertEqual(gain(),3.5)
        self.assertAlmostEqual(gain(k=-.0225),2.75)
        for args in (dict(k=.01),dict(bike=True),dict(width=5.),dict(goal=-1.6),
                     dict(i=5),dict(junction=6),dict(e=.8)):
            self.assertEqual(gain(**args),2.)

    def test_alignment_tracks_the_actual_ranked_origin(self):
        from network import Network
        from routes import alternatives
        def lane(k,points):
            return dict(id=k,group=1,width=5,flags=17,exits=[],incoming=[],points=points)
        graph=Network([lane(1,[(0,0,0),(100,0,0)]),
                       lane(2,[(0,0,0),(10,3,0),(100,0,0)])])
        s=replace(sample(),gx=100,gz=0)
        found={plan['parts'][0][0]:plan['alignment']
               for road,plan in alternatives(graph,s,22)}
        self.assertEqual(found,{1:[0,0,1,0],2:None})

    def test_launch_from_inside_bend_preserves_future_stations(self):
        from routes import launch_line
        from path import Path
        import cmath
        for sign in (-1,1):
            line=cmath.exp(.31j*sign)
            road=Path([-1j*sign,100*line-1j*sign],22)
            original=road.p[:]
            pin=road.goal
            self.assertIsNone(launch_line(road,22,(0,0,0,0)))
            self.assertIsNone(launch_line(road,22,(0,-sign,1,0)))
            self.assertEqual(road.p,original)
            count=launch_line(road,22,(0,0,1,0))
            self.assertIsNotNone(count)
            self.assertLess(abs(road.f[0].imag),.08)
            self.assertEqual(road.p[count:],original[count:])
            self.assertEqual(road.goal,pin)
            self.assertLess(max(map(abs,road.k)),.129)

    def test_only_terminal_marker_disappearance(self):
        s=sample()
        for change in (dict(air=0),dict(gx=0)):
            self.assertTrue(owned(s,replace(s,**change)))
        for change in (dict(gx=0,x=-4),dict(gx=0,vx=15),dict(epoch='9'),dict(car='truck'),dict(gx=1)):
            self.assertFalse(owned(s,replace(s,**change)))

    def test_no_stock_command(self):
        source=render()
        self.assertNotIn('EnableAutoDriveRequest',source)
        self.assertNotIn('TweakDB:SetFlat',source)
        self.assertNotIn('visuals.',source)
        self.assertEqual(source.count("listen('onUpdate'"),2)

    def test_disarmed_output(self):
        with Recorder() as backend:
            backend.submit(11,1,(0,.2,0,0))
        self.assertEqual(backend.frames,[(11,1,(0,.2,0,0))])

    def test_three_point_turn(self):
        job='1 2 -19.2 -19.2 0 49 49 .8'
        tile=Surface([job]+['0 0 0']*2401+[job])
        tile.clear=tile.distances(tile.blocked)
        ports=[(complex(x,6),-1+0j,11) for x in range(-9,9)]
        steps,lane=turnaround(tile,sample(),ports,True)
        self.assertEqual(lane,11)
        self.assertTrue(any(d<0 for d,k,p in steps))
        self.assertEqual(steps[-1][0],1)
        tile.clear=[0]*2401
        with self.assertRaises(ValueError):
            turnaround(tile,sample(),ports,True)

    def test_oblique_follower_and_crossing(self):
        from lattice import Body,contact
        from cmath import exp
        # Measured stationary car on the driver's rear quarter. Its
        # longitudinal axis points away from the proposed trajectory.
        car=Body(-3.8+3.2j,0,exp(.42j),0,2.75,1.16,.08,.01)
        def collision(other):
            return contact(0,2,1,0,0,1,[other],2.85,1.32)[0]
        self.assertFalse(collision(car))
        self.assertTrue(collision(replace(car,pos=1+6j,v=-12j)))
        self.assertTrue(collision(replace(car,pos=4+1j)))

    def test_actor_filter_is_identity_scoped(self):
        source=render()
        self.assertIn("local entity=o:GetEntityID()",source)
        self.assertIn("IsTagged(entity,'SilverhandDriverModelsStandIn')",source)

    def test_reserve_exit_beyond_sensor_range(self):
        from lattice import Planner,Curve
        road=SimpleNamespace(split={1:[110.]})
        planner=Planner(SimpleNamespace(road=road),35)
        shift=Curve(0,0,0,4.65,50,6)
        car=SimpleNamespace(planar=22)
        self.assertFalse(planner.return_reserved(car,0,0,shift))
        self.assertTrue(planner.return_reserved(car,0,0,replace(shift,goal=-4.65)))
        road.split[1]=[160.]
        self.assertTrue(planner.return_reserved(car,0,0,shift))

    def test_short_parallel_transfer_is_continuous(self):
        from routes import link_merges,select
        from network import Network
        from test_network import lane
        n=Network([lane(1,0,0,105),lane(2,0,5,105)])
        n.add_changes()
        s=replace(sample(),x=40,gx=100,gy=5)
        with self.assertRaises(ValueError):
            select(n,s,30)
        self.assertGreater(link_merges(n),0)
        r,plan=select(n,s,30)
        self.assertEqual([i for i,a,b in plan['parts']],[1,2])
        self.assertLess(abs(r.p[0]-40),.5)
        self.assertLess(abs(r.p[-1]-complex(100,5)),1.1)
        self.assertLess(max(map(abs,r.k)),.04)
        self.assertEqual(link_merges(n),0)
        stacked=Network([lane(1,0,0,105),lane(2,0,5,105,z=4)])
        self.assertEqual(link_merges(stacked),0)

    def test_junction_with_no_split(self):
        from lattice import Planner,Curve
        road=SimpleNamespace(split={},k=[0.]*200,end=199)
        planner=Planner(SimpleNamespace(road=road),37)
        car=SimpleNamespace(planar=14)
        shift=Curve(0,1.6,0,3.65,24,3)
        road.k[40]=.097
        self.assertFalse(planner.return_reserved(car,0,1.6,shift))
        road.k[40]=0
        road.k[160]=.097
        self.assertTrue(planner.return_reserved(car,0,1.6,shift))

    def test_dominated_entry_keeps_early_branch(self):
        from network import Network
        from test_network import lane,at
        n=Network([lane(1,0,0,350),lane(2,0,5,350)])
        from routes import link_merges
        link_merges(n)
        for station in (4,39,128,240,349):
            args=at(1,0),[at(2,station)]
            for blocked in (set(),{2}):
                results=[list(n.search(*args,blocked,frontier=v)) for v in (False,True)]
                self.assertEqual([x[:3] for x in results[0][:1]],[x[:3] for x in results[1][:1]])

    def test_preferences_do_not_override_braking(self):
        from style import Profile
        for speed in ('22','29','37'):
            style=Profile.parse(speed,'0','1','1')
            self.assertEqual(style.cinematic,speed!='22')
            for demand in (-1.,-.4,0.,.3,.9,1.):
                for slip in (.02,.22):
                    result=style.throttle(demand,slip,.45,.01,14,50)
                    self.assertLessEqual(result,demand)
                    self.assertGreaterEqual(result,min(demand,0))
        self.assertFalse(Profile.parse('37','1','1','1').slide)
        with self.assertRaises(ValueError):
            Profile.parse('80','0','0','0')

    def test_stable_steep_replacement(self):
        from engine import consistent_heading
        a=replace(sample(),fx=.9767,fz=.21463)
        self.assertTrue(consistent_heading(a,a))
        self.assertFalse(consistent_heading(a,replace(a,fz=-a.fz)))
        self.assertFalse(consistent_heading(a,replace(a,fx=.80,fy=.56)))
        self.assertFalse(consistent_heading(a,replace(a,fx=0.,fz=0.)))

    def test_short_stopped_transfer_needs_shared_boundary_and_real_exit(self):
        from routes import launch_merge
        from network import Network
        from test_network import lane
        a=lane(1,0,0,100)
        a['polygon']=[[0,-2.5],[100,-2.5],[100,2.5],[0,2.5]]
        b=lane(2,0,5,100,[(3,100,0)])
        b['polygon']=[[0,2.5],[100,2.5],[100,7.5],[0,7.5]]
        c=lane(3,100,5,350,prev=[2])
        s=replace(sample(),x=77,gx=300,gy=5)
        result=SimpleNamespace(end=1600),dict(miss=0)
        n=Network([a,b,c])
        road,plan=launch_merge(n,s,37,result)
        self.assertTrue(plan['launch_merge'])
        self.assertEqual(road.goal,300+5j)
        self.assertEqual(n.next[1],[])
        self.assertFalse(n.shifts)
        self.assertIsNone(launch_merge(n,replace(s,vx=1),37,result))
        for bad in (dict(group=2),dict(flags=145),dict(polygon=None),
                    dict(polygon=[[0,3],[100,3],[100,7],[0,7]]),dict(exits=[])):
            self.assertIsNone(launch_merge(Network([a,dict(b,**bad),c]),s,37,result))

    def test_dead_end_stop_stays_on_same_deck_and_original_side(self):
        from routes import select
        from network import Network
        from test_network import lane
        def approach(**changes):
            twin=dict(lane(3,190,5,100),flags=145)
            twin.update(changes)
            return Network([lane(1,0,0,100,[(2,100,0)]),
                            dict(lane(2,100,0,190,prev=[1]),flags=145),twin])
        s=replace(sample(),gx=106,gy=5)
        road,plan=select(approach(),s,29)
        self.assertEqual(road.goal,106+5j)
        self.assertEqual(road.stop_bound,1.25)
        self.assertEqual(road.ids[-1],2)
        self.assertEqual(road.p[-1].imag,0)
        for invalid in (approach(group=2),approach(incoming=[4]),
                        approach(points=[[190,5,.6],[100,5,.6]])):
            with self.assertRaises(ValueError):
                select(invalid,s,29)

    def test_parked_preview_for_outbound_only_junction(self):
        from engine import pin_hint
        from network import Network
        from test_network import lane
        arms=[lane(1,120,0,170),lane(2,120,0,65)]
        s=replace(sample(),x=20,gx=120,gy=0)
        self.assertEqual(pin_hint(Network(arms),s),'outbound')
        self.assertIsNone(pin_hint(Network(arms),replace(s,x=112)))
        self.assertIsNone(pin_hint(Network(arms),replace(s,vx=8)))
        self.assertIsNone(pin_hint(Network(arms+[lane(3,70,5,125)]),s))

    def test_access_approach_keeps_pin_and_deck(self):
        from engine import pin_hint
        from routes import select
        from network import Network
        from test_network import lane
        n=Network([lane(1,0,0,160)])
        s=replace(sample(),x=20,gx=120,gy=6.2)
        self.assertEqual(pin_hint(n,s),'offset')
        self.assertIsNone(pin_hint(n,replace(s,gy=4.7)))
        self.assertIsNone(pin_hint(n,replace(s,vx=5)))
        self.assertEqual(pin_hint(n,replace(s,gz=8)),'above')
        road,plan=select(n,s,22)
        self.assertTrue(plan['access'])
        self.assertEqual(road.goal,complex(120,6.2))
        self.assertGreater(abs(road.p[-1]-road.goal),6)
        for invalid in [replace(s,gy=9),replace(s,gz=s.gz+5),replace(s,gx=165)]:
            with self.assertRaises(ValueError):
                select(n,invalid,22)

    def test_split_wait_requires_fresh_departure_and_expires(self):
        from engine import Trip,clearing_split
        s=sample()
        car=SimpleNamespace(pos=18+.5j,velocity=9.,stamp=s.t,height=s.z)
        pilot=SimpleNamespace(why='split',i=0,road=SimpleNamespace(p=[0j],f=[1]),
            planner=SimpleNamespace(waiting={1:0},reservations={1:car}),
            c=SimpleNamespace(world=SimpleNamespace(observed={1})))
        trip=SimpleNamespace(rest=s.t-2.3,split_until=0.)
        self.assertTrue(Trip.wait_for_split(trip,pilot,s,None,[]))
        self.assertFalse(clearing_split(pilot,replace(s,t=s.t+.3)))
        pilot.c.world.observed.clear()
        self.assertFalse(clearing_split(pilot,s))
        self.assertTrue(Trip.wait_for_split(trip,pilot,replace(s,t=s.t+.4),None,[]))
        self.assertFalse(Trip.wait_for_split(trip,pilot,s,12,[]))
        pilot.c.world.observed.add(1)
        self.assertFalse(Trip.wait_for_split(trip,pilot,s,None,[car]))
        car.velocity=-8.
        self.assertFalse(clearing_split(pilot,s))
        car.velocity=8.
        car.stamp=s.t+2
        self.assertFalse(Trip.wait_for_split(trip,pilot,replace(s,t=s.t+2),None,[]))

    def test_queue_does_not_imply_closed_junction(self):
        from engine import queued
        s=sample()
        a=SimpleNamespace(pos=6.8-.4j,stamp=s.t,height=s.z)
        pilot=SimpleNamespace(why='body',c=SimpleNamespace(world=SimpleNamespace(tracks={1:a})))
        self.assertTrue(queued(pilot,s))
        for pos in (6.8+5j,-5+0j,27+0j):
            a.pos=pos
            self.assertFalse(queued(pilot,s))
        a.pos=6.8
        a.height+=6
        self.assertFalse(queued(pilot,s))

    def test_rear_quarter_hold_needs_a_fresh_adjacent_vehicle(self):
        from engine import queued
        s=sample()
        for sign in (-1,1):
            car=SimpleNamespace(pos=-4.5+sign*2.65j,stamp=s.t,height=s.z,
                                heading=1,pedestrian=False)
            world=SimpleNamespace(tracks={1:car},observed={1})
            pilot=SimpleNamespace(why='body',c=SimpleNamespace(world=world))
            self.assertTrue(queued(pilot,s))
            for key,value in [('stamp',s.t-.25),('stamp',s.t+.01),('height',s.z+6),
                              ('heading',-1),('pedestrian',True),('pos',-9+2.6j)]:
                old=getattr(car,key)
                setattr(car,key,value)
                self.assertFalse(queued(pilot,s))
                setattr(car,key,old)
            world.observed.clear()
            self.assertFalse(queued(pilot,s))

    def test_opposite_lane_requires_directed_group_and_original_pin(self):
        from network import Network
        from test_network import lane
        from reversal import approach
        s=replace(sample(),gx=115,gy=5)
        def create(group=1,z=0,reverse=True):
            other=lane(2,240 if reverse else -25,5,-25 if reverse else 240,z=z,group=group)
            return Network([lane(1,-25,0,240),other])
        road,record=next(approach(create(),s,22,()))
        self.assertEqual(road.reverse_lane,2)
        self.assertEqual(road.goal,complex(115,5))
        self.assertGreater(abs(road.goal-road.p[-1]),26)
        self.assertEqual(record['pin'],[115,5,0])
        for bad in (create(3),create(z=6),create(reverse=False)):
            self.assertIsNone(next(approach(bad,s,22,()),None))

    def test_fine_rows_require_both_lips_before_crossing_a_drain(self):
        from corridor import Row
        def joined(depth=.10,grade=.4,deck=0.,edges=2,far=0.,n=72):
            cells=[(0.,0.)]*n
            j=n//2
            cells[j:j+edges]=[(-depth,grade)]*edges
            cells[j+edges]=(far,0.)
            return len(Row(1,1,cells).intervals(0.,.5,0.,deck))==1
        for grade in (.4,-.4):
            self.assertTrue(joined(grade=grade))
            self.assertTrue(joined(grade=grade,n=36,edges=1))
        for invalid in (dict(deck=None),dict(deck=3.),dict(grade=.6),
                        dict(depth=-.08),dict(depth=.14),dict(edges=3),
                        dict(n=18,edges=1),dict(far=-999),dict(far=.14)):
            with self.subTest(invalid):
                self.assertFalse(joined(**invalid))

    def test_raised_strip_only_on_confirmed_deck(self):
        from corridor import Row
        r=Row(1,1,[(.2 if j<12 else 0,0) for j in range(18)])
        for z,deck in [(0,0),(.2,None),(0,.2),(.2,0)]:
            self.assertTrue(all(h==0 for _,_,h in r.intervals(z,1,0,deck)))
        self.assertEqual(r.intervals(.2,1,0,.2)[0][-1],.2)
        island=Row(1,1,[(.2 if 6<=j<=10 else 0,0) for j in range(18)])
        self.assertTrue(all(h==0 for _,_,h in island.intervals(.2,1,0,.2)))

    def test_same_lane_shoulder_bias_requires_continuous_occupied_deck(self):
        from corridor import Row,Corridor
        def supported(*,offset=.081,bias=.088,change=False,depth=2,hole=False):
            road=SimpleNamespace(deck=[0.]*40,ids=[1]*40)
            if change:
                road.ids[depth]=2
            c=Corridor(road,39)
            for j in range(2,depth+1):
                cells=[(offset if k>=5 else -.29,0) for k in range(18)]
                if hole and j==depth:
                    cells[7]=(-999.,0)
                c.rows[j]=Row(j,1.,cells)
            rows=c.sections(replace(sample(),t=1.,z=.42+bias),0,0.,branches=True)
            return any(j==depth and any(lo<=-1.25 and hi>=1.25 for lo,hi,_ in spans)
                       for j,spans,_ in rows)
        self.assertTrue(supported())
        for wrong in [dict(change=True),dict(depth=13),dict(hole=True),dict(bias=0),
                      dict(offset=.2),dict(offset=.105,bias=.071)]:
            self.assertFalse(supported(**wrong),wrong)

    def test_wheel_check_rejects_holes_and_posts(self):
        from departure import supported_wheels
        job='1 2 -19.2 -19.2 0 49 49 .8'
        t=Surface([job]+['0 0 0']*2401+[job])
        self.assertTrue(supported_wheels(t,0,1,0))
        t.posts.append(.5+.45j)
        self.assertFalse(supported_wheels(t,0,1,0))
        t.posts.clear()
        t.cells[t.index(.55)]=[-999.]
        self.assertFalse(supported_wheels(t,0,1,0))

    def test_deck_residual_needs_fresh_corroboration(self):
        from corridor import Corridor,Row
        c=Corridor(SimpleNamespace(deck=[0]*100),99)
        for seq,t in [(1,.2),(2,.2),(3,.34)]:
            c.ready=seq
            c.rows={j:Row(j,t,[(z,0)]*9) for j,z in [(26,0),(30,.31)]}
            c.check_grade_breaks(0,t)
            if seq<3:
                self.assertFalse(c.crests)
        self.assertEqual(c.crests,{26:8.})
        c.road.deck[30]=.31
        c.ready=4
        c.check_grade_breaks(0,.4)
        self.assertFalse(c.breaks)

    def test_entry_waits_through_transient_clear(self):
        from departure import Departure
        from unittest.mock import Mock
        tile=SimpleNamespace(room=lambda p:5,height=lambda p:0)
        d=Departure(tile,sample(),[(1,0,[(i*.5,1) for i in range(1,21)])],True)
        d.world=SimpleNamespace(refresh=Mock(),origin=0,forward=1,tracks={})
        s=replace(sample(),vx=2)
        scan=[10]+[100]*24
        scan[6]=4.5
        self.assertEqual(d.step(s,scan)[-1],'entrybrake')
        scan[6]=100
        self.assertEqual(d.step(replace(s,t=3.1),scan)[1],0)
        for stamp in (3.2,3.6,3.8):
            self.assertEqual(d.step(replace(s,t=stamp,vx=0),scan)[1],0)
        self.assertGreater(d.step(replace(s,t=3.9,vx=0),scan)[1],0)

    def test_short_lift_stops_before_survey_and_damage_vetoes(self):
        from engine import Trip
        from unittest.mock import Mock
        def new():
            trip=Trip(None,SimpleNamespace(bike=True,cruise=22),None,None,None,None)
            trip.driver=SimpleNamespace(retreat=False,abort=None)
            trip.inspect=Mock(return_value=(0,0,0,1,'survey'))
            return trip
        s=sample()
        trip=new()
        air=replace(s,air=1,vx=12)
        self.assertEqual(trip.tick(air,s,[],0)[-1],'arrest')
        for t in (3.1,3.15,3.5):
            self.assertEqual(trip.tick(replace(s,t=t),s,[],t-3)[-1],'arrest')
        trip.inspect.assert_not_called()
        self.assertEqual(trip.tick(replace(s,t=3.8),s,[],.8)[-1],'survey')
        trip.inspect.assert_called_once()
        for bad in [replace(s,t=3.21),replace(s,t=3.1,hp=99),replace(s,t=3.1,vz=-4)]:
            trip=new()
            trip.tick(air,s,[],0)
            self.assertEqual(trip.tick(bad,s,[],.1)[-1],'stopping')
            with self.assertRaisesRegex(ValueError,'impact'):
                trip.tick(replace(s,t=4),s,[],1)
            trip.inspect.assert_not_called()

    def test_rejoin_distinguishes_a_measured_shallow_dip_from_a_step(self):
        from departure import body_grid
        def scan(centre='-.09 .20 0',far='0 0 0',fine=True):
            header='1 1 -16 -16 .42 65 65 .5'
            cells=['0 0 0']*(65*65)
            cells[32*65+32]=centre
            cells[32*65+31]=far
            tile=Surface([header,*cells,header])
            tile.fine=fine
            self.assertTrue(tile.steps)
            return body_grid(tile,0,1,0)
        self.assertTrue(scan())
        self.assertFalse(scan(fine=False))
        self.assertFalse(scan('-.15 .20 0'))
        self.assertFalse(scan(far='-.09 0 0'))
        self.assertFalse(scan(far='-999'))
        self.assertFalse(scan('-.09 .20 0 .5 0'))
        self.assertFalse(scan('.16 0 0'))

    def test_rejoin_box_covers_edges_posts_and_holes(self):
        from departure import body_grid,open_pose
        header='1 1 -16 -16 .42 65 65 .5'
        cells=['0 0 0' if abs(j//65-32)<4 else '-999' for j in range(65*65)]
        tile=Surface([header]+cells+[header])
        tile.clear=tile.distances(tile.blocked)
        tile.fine=True
        self.assertTrue(open_pose(tile,0,1,0,False))
        self.assertFalse(body_grid(tile,0,1j,0))
        self.assertFalse(body_grid(tile,15,1,0))
        cells[32*65+37]='-999'
        damaged=Surface([header]+cells+[header])
        self.assertFalse(body_grid(damaged,0,1,0))
        cells[32*65+37]='0 0 0 2.5 1.2'
        post=Surface([header]+cells+[header])
        self.assertFalse(body_grid(post,0,1,0))

    def test_rejoin_preserves_reference_and_ownership(self):
        from engine import Trip,Profile
        from scenarios import fixture
        from routes import select
        from rollout import Clock
        c=fixture(4,'clear')
        road,_=select(c.scene.net,c.start,22)
        t=Trip(road,Profile(22,False,False,False),None,c.scene.net,Clock(),None)
        t.rejoin=road,10
        s=replace(c.start,x=20,y=0,fx=1,fy=0)
        self.assertEqual(t.resume_road(s)[-1],'rejoined')
        self.assertIs(t.driver.road,road)
        self.assertEqual(t.driver.road.goal,complex(s.gx,s.gy))
        self.assertIsNone(t.rejoin)
        t.rejoin=road,10
        with self.assertRaisesRegex(ValueError,'wrong recovery deck'):
            t.resume_road(replace(s,z=8))
