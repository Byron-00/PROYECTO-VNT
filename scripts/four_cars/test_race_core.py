import math
import unittest
from race_core import RaceState, LapCounter, formation, HEADING


class CoreTests(unittest.TestCase):
    def test_exact_adjacent_centre_distances_and_unique_poses(self):
        p = formation()
        self.assertEqual(len(p),4)
        for a,b in zip(p,p[1:]):
            self.assertAlmostEqual(math.dist(a[:2],b[:2]),5.,places=10)
        self.assertEqual(len(set(p)),4)

    def test_start_gate_and_no_individual_early_stop(self):
        s = RaceState()
        self.assertEqual(s.speed_limit(0,3.,3.),0.)
        self.assertTrue(s.start())
        self.assertFalse(s.start())
        s.phase='NORMAL'
        # Completing ten laps does not park one car in front of the others.
        s.laps[0].laps=[{}]*10
        self.assertGreater(s.speed_limit(0,3.,3.),0.)

    def advance_blue(self,s,progress,t):
        poses=list(s.initial)
        x,y,h=poses[0]
        poses[0]=(x+progress*math.cos(h),y+progress*math.sin(h),h)
        s.update(poses,[3.,1.,1.,1.],[0,0,0,0],t,t)

    def test_passing_one_is_not_success_and_hold_is_required(self):
        s=RaceState()
        s.start()
        # Incremental poses avoid the teleport detector.
        for j in range(1,81):
            self.advance_blue(s,j*.1,j*.02)
        self.assertEqual(s.passed,[True,False,False])
        self.assertEqual(s.phase,'PASS')
        for j in range(81,171):
            self.advance_blue(s,j*.1,j*.02)
        self.assertEqual(s.passed,[True,True,True])
        self.assertEqual(s.phase,'PASS')
        self.advance_blue(s,17.1,4.)
        self.assertEqual(s.phase,'NORMAL')
        self.assertFalse(s.summary()['full_race_success'])

    def test_collision_overrides_pass_and_stops_everyone(self):
        s=RaceState()
        s.start()
        s.update(s.initial,[0]*4,[0,0,1,0],.1,.1)
        self.assertEqual(s.phase,'FAILED')
        self.assertTrue(s.collisions[2])
        for i in range(4):
            self.assertEqual(s.speed_limit(i,3.,3.),0.)

    def test_following_brakes_close_leader(self):
        s=RaceState()
        s.start()
        s.phase='NORMAL'
        s.poses=[(0.,0.,0.),(1.,0.,0.),(-20.,0.,0.),(-30.,0.,0.)]
        s.speeds=[3.,0.,0.,0.]
        self.assertEqual(s.speed_limit(0,3.,3.),0.)

    def test_permanently_stopped_car_does_not_waste_a_full_run(self):
        s=RaceState()
        s.start()
        s.update(s.initial,[0]*4,[0]*4,0.,0.)
        s.update(s.initial,[0]*4,[0]*4,30.1,30.1)
        self.assertIn('STALLED_FOR_30_SIM_SECONDS',s.reason)

    def test_success_requires_all_four_ten_laps(self):
        s=RaceState()
        s.start()
        s.phase='NORMAL'
        s.normal_since=0.
        for c in s.laps[:3]:
            c.laps=[{}]*10
        s.update(s.initial,[0]*4,[0]*4,1.,1.)
        self.assertFalse(s.finished)
        s.laps[3].laps=[{}]*10
        s.update(s.initial,[0]*4,[0]*4,2.,2.)
        self.assertEqual(s.phase,'COMPLETE')
        self.assertTrue(s.summary()['full_race_success'])

    def test_additional_overtake_is_not_accepted(self):
        s=RaceState()
        s.start()
        s.phase='NORMAL'
        s.normal_since=0.
        s.poses=[(0.,0.,0.),(2.,0.,0.),(-20.,0.,0.),(-30.,0.,0.)]
        s.laps=[LapCounter(p) for p in s.poses]
        s.update(s.poses,[0]*4,[0]*4,1.,1.)
        s.update([(0.,0.,0.),(0.,.7,0.),(-20.,0.,0.),(-30.,0.,0.)],[0]*4,[0]*4,2.,2.)
        s.update([(0.,0.,0.),(-2.,.7,0.),(-20.,0.,0.),(-30.,0.,0.)],[0]*4,[0]*4,3.,3.)
        self.assertIn('ADDITIONAL_OVERTAKE',s.reason)

    def test_short_check_is_explicitly_not_full_race(self):
        s=RaceState(check_pass=True)
        s.start()
        s.phase='NORMAL'
        s.normal_since=0.
        s.update(s.initial,[0]*4,[0]*4,2.1,2.1)
        self.assertEqual(s.phase,'CHECK_PASS_OK')
        self.assertFalse(s.summary()['full_race_success'])

    def test_lap_counter_rejects_jitter_teleport_and_backward_crossing(self):
        c=LapCounter((0.,0.,0.))
        for j in range(50):
            c.update((.05 if j%2 else -.05,0.,0.),j*.1,j*.1)
        self.assertEqual(len(c.laps),0)
        with self.assertRaises(ValueError):
            c.update((10.,0.,0.),6.,6.)
        c=LapCounter((0.,0.,0.))
        c.armed=True
        c.distance=120.
        c.started=c.wall_started=0.
        c.previous=(.2,0.)
        self.assertIsNone(c.update((-.2,0.,0.),100.,100.))

    def test_one_full_rectangle_counts_once(self):
        c=LapCounter((0.,0.,0.))
        t=0.
        def line(x1,y1,x2,y2,yaw):
            nonlocal t
            steps=math.ceil(math.hypot(x2-x1,y2-y1))
            for j in range(1,steps+1):
                t+=.5
                c.update((x1+(x2-x1)*j/steps,y1+(y2-y1)*j/steps,yaw),t,t)
        line(0,0,60,0,0.)
        line(60,0,60,20,math.pi/2)
        line(60,20,-10,20,math.pi)
        line(-10,20,-10,0,-math.pi/2)
        line(-10,0,1,0,0.)
        self.assertEqual(len(c.laps),1)
        self.assertFalse(c.armed)


if __name__=='__main__':
    unittest.main()
