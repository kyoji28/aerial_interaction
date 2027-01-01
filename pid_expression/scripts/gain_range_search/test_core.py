import csv
import math
import tempfile
import unittest
from pathlib import Path

import yaml
from core import *

CFG=yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())


class CoreTests(unittest.TestCase):
    def test_grid(self):
        validate(CFG)
        self.assertEqual(len(grid(CFG)),343)
        self.assertEqual(len(set(grid(CFG))),343)
        self.assertEqual(grid(CFG)[0],(0,0,0))
        self.assertEqual(grid(CFG)[-1],(50,20,50))

    def test_pose(self):
        self.assertEqual(angle_error((0,0,0,1)),(0,0))
        a=math.radians(30)
        self.assertAlmostEqual(angle_error((math.sin(a/2),0,0,math.cos(a/2)))[0],a)
        self.assertAlmostEqual(angle_error((0,0,math.sin(a/2),math.cos(a/2)))[1],a)

    def test_hold(self):
        h=Hold(.1,2.)
        for i in range(40):
            self.assertFalse(h.observe(i/20,True))
        self.assertTrue(h.observe(2,True))
        self.assertFalse(h.observe(2.2,True))
        self.assertFalse(h.observe(2.25,False))

    def test_hover(self):
        s=Sample(1,(0,0,1),0,0,5,joints=CFG["joints"])
        self.assertTrue(hover_ok(s,CFG))
        s.pos=(CFG['hover']['position']+.001,0,1)
        self.assertFalse(hover_ok(s,CFG))

    def test_hover_revised_limits(self):
        h = CFG["hover"]
        self.assertEqual(
            (h["position"], h["angle"], h["velocity"]),
            (.20, .15, .15)
        )

        s = Sample(
            1., (.20, -.20, 1.), .15, .15, 5,
            vel=(.15, -.15, 0),
            joints=CFG["joints"]
        )
        self.assertTrue(hover_ok(s, CFG))

        for key, value in (
                ("pos", (.201, 0, 1.)),
                ("tilt", .151),
                ("yaw", .151),
                ("vel", (.151, 0, 0))
        ):
            q = Sample(
                1., (0, 0, 1.), 0, 0, 5,
                joints=CFG["joints"]
            )
            setattr(q, key, value)
            self.assertFalse(hover_ok(q, CFG))

    def test_pass(self):
        m=Monitor(CFG,0,26,28)
        for i in range(561):
            m.observe(Sample(i/20,(0,0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],PASS)
        self.assertIn("最大X偏差_m",m.metrics())

    def test_persistent_exceed(self):
        m=Monitor(CFG,0,26,28)
        for i in range(11):
            m.observe(Sample(i/20,(1.3,0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],FAIL)

    def test_short_exceed_not_fail(self):
        m=Monitor(CFG,0,26,28)
        for i in range(561):
            m.observe(Sample(i/20,((1.3 if i<8 else 0),0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],PASS)

    def test_independent_thresholds(self):
        m=Monitor(CFG,0,26,28)
        for i in range(561):
            x,y=((1.3,0) if i<8 else (0,1.3) if i<16 else (0,0))
            m.observe(Sample(i/20,(x,y,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],PASS)

    def test_missing_sample(self):
        m=Monitor(CFG,0,26,28)
        for t in (0,.05,.1,.3):
            m.observe(Sample(t,(0,0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],UNKNOWN)

    def test_final_error(self):
        m=Monitor(CFG,0,26,28)
        for i in range(561):
            m.observe(Sample(i/20,(.16,0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],FAIL)

    def test_final_window_not_extended(self):
        m=Monitor(CFG,0,26,28)
        for i in range(540):
            m.observe(Sample(i/20,(0,0,1),0,0,5),(0,0,1))
        self.assertEqual(m.finish()[0],UNKNOWN)

    def test_flight_state(self):
        m=Monitor(CFG,0,26,28)
        m.observe(Sample(0,(0,0,1),0,0,4),(0,0,1))
        self.assertEqual(m.finish()[0],FAIL)

    def test_resume_and_retries(self):
        c=(0,0,0)
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);(d/"rosbag").mkdir()
            j=Journal(d,CFG,"full")
            def result(status):
                _,_,(rep,retry)=j.progress(c,"探索")
                row,bag=j.allocate(c,"探索",rep,retry)
                bag.touch()
                j.complete(row,status,"テスト",{})
                return row
            a=result(PASS)
            result(UNKNOWN)
            j=Journal(d,CFG,"full",True)
            self.assertEqual(j.progress(c,"探索")[2],(2,1))
            row,bag=j.allocate(c,"探索",2,1)
            bag.touch()
            j=Journal(d,CFG,"full",True)
            self.assertEqual(j.rows[-1]["判定"],INTERRUPTED)
            self.assertEqual(j.progress(c,"探索")[2],(2,1))
            result(FAIL)
            self.assertEqual(j.progress(c,"探索"),([PASS,FAIL,PENDING],REJECTED,None))
            self.assertEqual(len(set(r["試行番号"] for r in j.rows)),4)
            # 除外済み条件の試行を復活させない。
            j=Journal(d,CFG,"full",True)
            self.assertEqual(j.progress(c,"探索")[1],REJECTED)
            self.assertTrue((d/"xy_gain_results.csv").exists())

    def test_exhausted_unknown(self):
        c=(0,0,0)
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);(d/"rosbag").mkdir()
            j=Journal(d,CFG,"pilot")
            for i in range(2):
                self.assertEqual(j.progress(c,"探索")[2],(1,i))
                row,_=j.allocate(c,"探索",1,i)
                j.complete(row,UNKNOWN,"テスト",{})
            self.assertEqual(j.progress(c,"探索"),([UNKNOWN,PENDING,PENDING],UNKNOWN,None))
            j=Journal(d,CFG,"pilot",True)
            self.assertEqual(j.progress(c,"探索"),([UNKNOWN,PENDING,PENDING],UNKNOWN,None))
            self.assertEqual(len(j.rows),2)

    def test_hover_angular_velocity_revision(self):
        s = Sample(
            1, (0, 0, 1), 0, 0, 5,
            omega=(.1268, -.15, .30),
            joints=CFG["joints"]
        )
        self.assertTrue(hover_ok(s, CFG))
        s.omega = (0, 0, .3001)
        self.assertFalse(hover_ok(s, CFG))

    def test_retry_config_revision(self):
        import copy
        validate(CFG)
        self.assertEqual(CFG["max_retries"],1)
        wrong=copy.deepcopy(CFG)
        wrong["max_retries"]=2
        with self.assertRaises(ValueError):
            validate(wrong)

    def test_three_passes(self):
        c=tuple(CFG["baseline_xy"])
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);(d/"rosbag").mkdir()
            j=Journal(d,CFG,"baseline")
            for i in range(1,4):
                row,_=j.allocate(c,"探索",i,0)
                j.complete(row,PASS,"テスト",{})
            self.assertEqual(j.progress(c,"探索")[1],ACCEPTED)
            with (d/"accepted_xy_gain_combinations.csv").open(encoding="utf-8-sig") as f:
                self.assertEqual(len(list(csv.DictReader(f))),1)

if __name__=="__main__":
    unittest.main()
