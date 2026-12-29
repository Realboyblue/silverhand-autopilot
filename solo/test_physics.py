"""CPU-only unit tests. No private recordings required."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'independent'))
from drive import Stop,state
from physics import Vehicle,bike_commands,bike_hold,bike_response,evaluate,pedal,segments,stops

GO=(0,1,0,0)
PARK=(0,0,0,1)
BACK=(0,0,.48,0)


def start():
    return state('0 2 car 0 .033 0 0 .42 0 0 0 1 0 0 100 0 0 -1 1 0 1800 210 0 0 0'.split())


def simulate(vehicle,controls,ticks):
    for _ in range(ticks):
        vehicle.step(controls,1/30)
    return vehicle.state


class VehicleTests(unittest.TestCase):
    def test_manual_combined_stop_keeps_service_braking(self):
        moving=replace(start(),vx=35.,gear=4)
        combined=Vehicle(moving)
        result=simulate(combined,(0,0,1,1),60)
        self.assertLess(result.speed,16)
        self.assertGreater(result.speed,9)
        self.assertGreater(simulate(Vehicle(moving),PARK,60).speed,25)
        self.assertEqual(simulate(combined,(0,0,1,1),80).speed,0)

    def test_same_seed_and_inputs(self):
        a,b=Vehicle(start()),Vehicle(start())
        for command,dt in [(GO,.031),((.44,1,0,0),.046),(GO,.029)]*35:
            self.assertEqual(a.step(command,dt),b.step(command,dt))
        self.assertEqual(a.state.seq,105)
        self.assertEqual((a.state.gx,a.state.car),(210,'car'))
        self.assertTrue(19<a.state.speed<26)

    def test_original_state_unchanged(self):
        original=start()
        vehicle=Vehicle(original)
        simulate(vehicle,GO,31)
        self.assertEqual(original,start())

    def test_quantized_triggers_and_delay(self):
        self.assertEqual(pedal(30/255),0)
        self.assertEqual(pedal(1),1)
        self.assertAlmostEqual(pedal(.2),21/225)
        v=Vehicle(start())
        self.assertEqual(v.step(GO,.03).gas,0)
        self.assertEqual(v.step(GO,.03).gas,0)
        self.assertEqual(v.step(GO,.03).gas,1)

    def test_reverse_and_full_stop(self):
        v=Vehicle(start())
        self.assertLess(simulate(v,BACK,9).speed,-1.)
        self.assertEqual(simulate(v,PARK,60).speed,0.)
        self.assertEqual(simulate(v,GO,10).gear,1)
        self.assertGreater(v.state.speed,.5)

    def test_steering_deadzone_and_sign(self):
        for sign in (-1,1):
            v=Vehicle(start())
            simulate(v,(.35*sign,1,0,0),36)
            self.assertAlmostEqual(v.state.y,0.,places=5)
            simulate(v,(.55*sign,.3,0,0),18)
            self.assertLess(sign*v.state.fy,0)
            self.assertLess(sign*v.state.y,0)

    def test_traction_grade_and_lean(self):
        level=Vehicle(start())
        hill=Vehicle(replace(start(),fz=.1))
        wet=Vehicle(start())
        wet.traction=.45
        bike=Vehicle(replace(start(),mass=380),bike=True)
        for v in (level,hill,wet,bike):
            simulate(v,(.51,1,0,0),33)
        self.assertLess(wet.state.speed,level.state.speed)
        self.assertLess(hill.state.speed,level.state.speed)
        self.assertGreater(hill.state.z,level.state.z)
        self.assertLess(bike.lean,0)
        self.assertNotEqual(bike.state.speed,level.state.speed)

    def test_bike_backpedal_and_yaw(self):
        bike=Vehicle(replace(start(),mass=380),bike=True)
        pose=simulate(bike,(1,0,.5,0),45)
        self.assertTrue(-2<pose.speed<-1)
        self.assertGreater(bike.yaw,0)
        arm=(pose.vy*pose.fx-pose.vx*pose.fy)/bike.yaw
        self.assertTrue(.7<arm<1.)
        self.assertGreaterEqual(simulate(bike,BACK,100).speed,-3.01)
        self.assertEqual(simulate(bike,PARK,60).speed,0.)

    def test_bike_has_specific_shift_bands(self):
        bike=Vehicle(replace(start(),mass=380),bike=True)
        self.assertEqual(simulate(bike,GO,60).gear,2)
        self.assertTrue(17<simulate(bike,GO,30).speed<21)
        self.assertTrue(30<simulate(bike,GO,210).speed<36)

    def test_startup_pedal_gate_does_not_queue_old_commands(self):
        with self.assertRaises(ValueError):
            Vehicle(start(),bike=True,pedal_gate_s=float('nan'))
        v=Vehicle(replace(start(),mass=380),bike=True,pedal_gate_s=1.33)
        pose=simulate(v,(.92,0,.55,0),35)
        self.assertEqual((pose.speed,pose.brake,pose.centered),(0,0,0))
        pose=simulate(v,(0,0,0,0),15)
        self.assertEqual((pose.speed,pose.brake),(0,0))
        self.assertGreater(simulate(v,(0,.55,0,0),10).speed,1.)

    def test_bike_reverse_replay_includes_startup_and_brake(self):
        v=Vehicle(replace(start(),mass=380),bike=True,pedal_gate_s=1.33)
        rows=[]
        for cmd in [(.88,0,.5,0)]*91+[PARK]*31:
            rows.append((v.state,cmd,()))
            v.step(cmd,1/30)
        result=bike_commands(rows)
        self.assertAlmostEqual(result['pedal_gate_s'],1.33,places=2)
        self.assertGreater(result['reverse']['observed_turn_rad'],.7)
        self.assertAlmostEqual(result['reverse']['position_error_m'],0.,places=3)

    def test_bike_entry_steering_gain(self):
        v=Vehicle(replace(start(),vx=2.7,gear=1,mass=380),bike=True)
        simulate(v,(.67,.19,0,0),27)
        self.assertTrue(.17<-v.yaw/v.state.planar<.23)
        self.assertLess(v.state.y,0.)

    def test_bike_downshift_reduces_braking_temporarily(self):
        v=Vehicle(replace(start(),vx=8.4,gear=2,mass=380),bike=True)
        v.pressure=.45
        pose=simulate(v,BACK,12)
        self.assertEqual(pose.gear,1)
        self.assertGreater(pose.speed,7.3)
        self.assertLess(simulate(v,BACK,12).speed,5.5)

    def test_downhill_creep_fails_real_rest_gate(self):
        bike=Vehicle(replace(start(),mass=380,vx=3.45,fz=-.168),bike=True)
        stop=Stop()
        rows=[]
        for dt in [.029,.034,.031]*36:
            s=bike.state
            rows.append((s,PARK,()))
            self.assertEqual(stop.step(s),PARK[1:])
            self.assertFalse(stop.settled(s))
            bike.step(PARK,dt)
        check=bike_hold(rows)
        self.assertEqual(check['predicted']['held_s'],0.)
        self.assertAlmostEqual(check['observed']['final_mps'],.19,places=2)
        self.assertEqual(check['speed_mae_mps'],0.)
        self.assertTrue(1.5<simulate(bike,(0,0,0,0),60).planar<1.9)

    def test_downhill_from_rest_cannot_earn_stopped_time(self):
        for cmd in (PARK,(0,0,0,0)):
            bike=Vehicle(replace(start(),mass=380,fz=-.154),bike=True)
            stop=Stop()
            for _ in range(60):
                stop.step(bike.state)
                self.assertFalse(stop.settled(bike.state))
                bike.step(cmd,.03)
            self.assertGreater(bike.state.planar,.14)

    def test_shallower_grade_and_other_vehicle_holds(self):
        for mass,pitch in ((380,-.121),(380,.17),(1800,-.168)):
            vehicle=Vehicle(replace(start(),mass=mass,vx=3.5,fz=pitch),bike=mass==380)
            self.assertEqual(simulate(vehicle,PARK,75).planar,0.)
            self.assertEqual(simulate(vehicle,(0,0,0,0),30).planar,0.)

    def test_bike_velocity_check_skips_stationary(self):
        data=[(replace(start(),seq=i,t=i*.04),False) for i in range(31)]
        result=bike_response(data)
        self.assertEqual(result['moving']['n'],0)
        self.assertIsNone(result['median_lateral_arm_m'])

    def test_motion_checks(self):
        v=Vehicle(start())
        for command,dt in [((1.1,0,0,1),.03),((0,0,-.1,0),.03),
                            ((0,float('nan'),0,0),.04),(PARK,0),(PARK,.8)]:
            with self.assertRaises(ValueError):
                v.step(command,dt)
        self.assertEqual(v.state,start())

    def test_replay_intervals_and_missing_input(self):
        v=Vehicle(start())
        rows=[]
        for i in range(160):
            cmd=GO if i<50 else (0,0,.72,0) if i<89 else PARK
            rows.append((v.state,cmd,()))
            v.step(cmd,.033)
        runs=list(segments(rows))
        self.assertEqual(len(runs),1)
        self.assertEqual(len(list(segments(rows[:23]+rows[24:]))),2)
        fit=evaluate([rows])
        self.assertGreater(fit['1s']['n'],1)
        self.assertEqual(fit['1s']['position_m']['mae'],0)

    def test_drift_no_change_without_pulse(self):
        a,b=Vehicle(start()),Vehicle(start(),drift=True)
        for command in [GO]*48+[(.6,.3,0,0)]*18+[(0,0,.9,0)]*27:
            self.assertEqual(a.step(command,.033),b.step(command,.033))

    def test_stop_forecast(self):
        v=Vehicle(start())
        samples=[]
        for cmd in [GO]*39+[(0,0,.72,0)]*21+[PARK]*85:
            samples.append((v.state,cmd))
            v.step(cmd,.033)
        braking=list(stops(samples))
        self.assertEqual(len(braking),1)
        self.assertAlmostEqual(*braking[0],places=2)
        self.assertEqual(list(stops(samples[:55])),[])


if __name__=='__main__':
    unittest.main()
