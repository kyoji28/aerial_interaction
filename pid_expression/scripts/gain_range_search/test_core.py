import csv
import copy
import json
import math
import tempfile
import unittest
from pathlib import Path

import yaml
from core import *

CFG=yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())
ORIGIN=(0,0,1)
ORIGIN_WINDOW=path_windows([ORIGIN])[0]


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
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        for i in range(561):
            m.observe(Sample(i/20,(0,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)
        self.assertIn("最大X偏差_m",m.metrics())

    def test_persistent_exceed(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        n=math.ceil(CFG["limits"]["exceed_seconds"] * 20)
        for i in range(n+1):
            m.observe(Sample(i/20,(1.3,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
            if i<n:
                self.assertIsNone(m.status)
        self.assertEqual(m.finish(),(FAIL,"経路逸脱連続超過"))

    def test_short_exceed_not_fail(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        for i in range(561):
            m.observe(Sample(i/20,((1.3 if i<8 else 0),0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)

    def test_independent_thresholds(self):
        # 経路とYawは別の持続タイマ。合算すると0.5秒を超える条件で検証する。
        cfg=copy.deepcopy(CFG)
        cfg["limits"]["exceed_seconds"]=.5
        m=Monitor(cfg,0,28-cfg["limits"]["final_hold"],28)
        for i in range(561):
            x=.7 if i<8 else 0
            yaw=math.radians(35) if 8<=i<16 else 0
            m.observe(Sample(i/20,(x,0,1),0,yaw,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)
        self.assertAlmostEqual(m.metrics()["経路逸脱連続超過最大_s"],.35)

    def test_path_projection_3d_and_endpoint_clamping(self):
        windows=path_windows([(0,0,1),(2,0,1)])
        distance,progress=path_projection((1,.3,1.4),windows[1])
        self.assertAlmostEqual(distance,.5)
        self.assertAlmostEqual(progress,1.)
        self.assertEqual(path_projection((3,0,1),windows[1]),(1.,2.))
        self.assertEqual(path_projection((-1,0,1),windows[1]),(1.,0.))
        # 斜めの3次元線分。
        self.assertAlmostEqual(path_projection((1,1,2),path_windows(
            [(0,0,1),(2,2,3)])[1])[0],0.)

    def test_path_window_current_previous_only(self):
        points=[(0,0,1),(2,0,1),(2,2,1),(0,2,1),(0,0,1)]
        windows=path_windows(points)
        # 現在の線分に加え、一つ前は許容。二つ前や未来は除外。
        self.assertEqual(path_projection((1,0,1),windows[2]),(0.,1.))
        self.assertEqual(path_projection((2,1,1),windows[2]),(0.,3.))
        self.assertEqual(path_projection((1,0,1),windows[3])[0],1.)
        self.assertEqual(path_projection((1,2,1),windows[1])[0],2.)
        self.assertEqual(path_projection((0,0,1),windows[0]),(0.,0.))

    def test_path_duplicate_waypoint(self):
        points=[ORIGIN,(2,0,1),(2,0,1),(2,2,1)]
        windows=path_windows(points)
        self.assertEqual(path_projection((1,0,1),windows[2]),(0.,1.))
        self.assertEqual(path_projection((2,0,1),windows[2]),(0.,2.))
        self.assertEqual(path_projection((1,0,1),windows[3])[0],1.)
        self.assertEqual(path_projection((2,1,1),windows[3]),(0.,3.))
        self.assertEqual(path_projection((0,0,1),path_windows([ORIGIN,ORIGIN])[1]),(0.,0.))

    def test_target_lag_on_path_not_failure(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        p=(2,0,1)
        window=path_windows([ORIGIN,p])[1]
        for i in range(561):
            # 旧X偏差閾値1.2mを超えるが、経路上にいる。
            if i<40:
                m.observe(Sample(i/20,(.2,0,1),0,0,5),p,window)
            else:
                m.observe(Sample(i/20,ORIGIN,0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)
        self.assertAlmostEqual(m.metrics()["最大X偏差_m"],1.8)
        self.assertAlmostEqual(m.metrics()["最大経路逸脱_m"],0.)
        self.assertAlmostEqual(m.metrics()["最大経路投影進捗_m"],.2)

    def test_path_threshold_boundary(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        self.assertEqual(CFG["limits"]["path_distance"],.6)
        for i in range(561):
            pos=(.6,0,1) if i<40 else ORIGIN
            m.observe(Sample(i/20,pos,0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)
        self.assertAlmostEqual(m.metrics()["最大経路逸脱_m"],.6)
        self.assertEqual(m.metrics()["経路逸脱連続超過最大_s"],0.)

    def test_path_exceed_continues_across_switch(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        points=[ORIGIN,(2,0,1),(2,2,1)]
        windows=path_windows(points)
        for i in range(math.ceil(CFG["limits"]["exceed_seconds"] * 20) + 1):
            active=1 if i<5 else 2
            m.observe(Sample(i/20,(1,-.61,1),0,0,5),points[active],windows[active])
        self.assertEqual(m.finish(),(FAIL,"経路逸脱連続超過"))
        self.assertAlmostEqual(m.metrics()["経路逸脱連続超過最大_s"],math.ceil(CFG["limits"]["exceed_seconds"] * 20)/20)
        self.assertAlmostEqual(m.metrics()["最大経路逸脱_m"],.61)
        self.assertEqual(json.loads(m.metrics()["閾値超過詳細"])["経路逸脱"],[[0.,None]])

    def test_path_exceed_resets_after_return(self):
        # 2回の超過時間を誤って合算すると不合格となるテスト用閾値。
        cfg=copy.deepcopy(CFG)
        cfg["limits"]["exceed_seconds"]=.5
        m=Monitor(cfg,0,28-cfg["limits"]["final_hold"],28)
        for i in range(561):
            x=.61 if i<8 or 10<=i<18 else 0
            m.observe(Sample(i/20,(x,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],PASS)
        self.assertEqual(len(json.loads(m.metrics()["閾値超過詳細"])["経路逸脱"]),2)

    def test_final_window_still_endpoint_not_path(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        # 最後の線分上で停止しても、最終目標から離れていれば不合格。
        x=CFG["limits"]["final_position"]+.1
        window=path_windows([(x+.1,0,1),ORIGIN])[1]
        for i in range(561):
            m.observe(Sample(i/20,(x,0,1),0,0,5),ORIGIN,window)
        self.assertEqual(m.finish(),(FAIL,"最終位置維持条件を満たさない"))
        self.assertAlmostEqual(m.metrics()["最大経路逸脱_m"],0.)

    def test_attitude_limits_unchanged(self):
        for field,reason in (("tilt","傾斜角連続超過"),("yaw","Yaw誤差連続超過")):
            with self.subTest(field=field):
                m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
                for i in range(math.ceil(CFG["limits"]["exceed_seconds"] * 20) + 1):
                    s=Sample(i/20,ORIGIN,0,0,5)
                    setattr(s,field,math.radians(31))
                    m.observe(s,ORIGIN,ORIGIN_WINDOW)
                self.assertEqual(m.finish(),(FAIL,reason))

    def test_ground_unchanged(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        m.observe(Sample(0,(0,0,0),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish(),(FAIL,"CoGが地面以下に到達"))

    def test_path_config_validation(self):
        for value in (0,-.1,float("nan"),float("inf"),[.6]):
            config=copy.deepcopy(CFG)
            config["limits"]["path_distance"]=value
            with self.assertRaises(ValueError):
                validate(config)
        config=copy.deepcopy(CFG)
        del config["limits"]["path_distance"]
        config["limits"]["position"]=[1.2,1.2,.6]
        with self.assertRaises(ValueError):
            validate(config)

    def test_path_metrics_csv_roundtrip(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        m.observe(Sample(0,(.61,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            j=Journal(d,CFG,"baseline")
            row,_=j.allocate(tuple(CFG["baseline_xy"]),"探索",1,0)
            j.complete(row,UNKNOWN,"テスト",m.metrics())
            j=Journal(d,CFG,"baseline",True)
            self.assertAlmostEqual(float(j.rows[0]["最大経路逸脱_m"]),.61)
            self.assertIn("経路逸脱",json.loads(j.rows[0]["閾値超過詳細"]))

    def test_missing_sample(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        for t in (0,.05,.1,.3):
            m.observe(Sample(t,(0,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],UNKNOWN)

    def test_final_error(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        # 閾値を設定値から取得。経路上で停止しても最終地点から遠ければ不合格。
        x=CFG["limits"]["final_position"]+.01
        window=path_windows([(x,0,1),ORIGIN])[1]
        for i in range(561):
            m.observe(Sample(i/20,(x,0,1),0,0,5),ORIGIN,window)
        self.assertEqual(m.finish(),(FAIL,"最終位置維持条件を満たさない"))
        self.assertAlmostEqual(m.metrics()["最終維持窓最大距離_m"],x)

    def final_case(self, position_at):
        # 幾何学・時間窓のテストは固定のテスト用設定を使用し、
        # 実験configの閾値を変更しても期待値が変わらないようにする。
        cfg=copy.deepcopy(CFG)
        cfg["limits"].update({"path_distance":.6,"final_position":.4,
                              "final_hold":1.,"sample_gap":.1})
        m=Monitor(cfg,0,27,28)
        for i in range(561):
            t=i/20
            m.observe(Sample(t,position_at(t),0,0,5),ORIGIN,ORIGIN_WINDOW)
        return m

    def test_final_distance_diagonal_3d(self):
        # 各軸が0.4m未満でも、3次元距離が0.4m超なら不合格。
        m=self.final_case(lambda t:(.25,.25,1.25) if t>=27 else ORIGIN)
        self.assertEqual(m.finish(),(FAIL,"最終位置維持条件を満たさない"))
        self.assertAlmostEqual(m.metrics()["最終維持窓最大距離_m"],math.sqrt(3)*.25)
        self.assertEqual(m.metrics()["最終維持判定"],"満たさない")

    def test_final_distance_boundary_and_inside(self):
        for p in ((.4,0,1),(.2,.2,1.2)):
            with self.subTest(position=p):
                m=self.final_case(lambda t:p if t>=27 else ORIGIN)
                self.assertEqual(m.finish()[0],PASS)
                self.assertAlmostEqual(m.metrics()["最終位置距離_m"],math.dist(p,ORIGIN))
                self.assertEqual(m.metrics()["最終維持判定"],"満たす")

    def test_final_distance_not_norm_of_independent_maxima(self):
        # 独立に記録したX/Y/Z最大偏差のノルムは半径を超えるが、
        # 同時刻の距離は全サンプルで0.3mなので合格。
        m=self.final_case(lambda t:ORIGIN if t<27 else
                          (.3,0,1) if t<27.3 else (0,.3,1) if t<27.6 else (0,0,1.3))
        self.assertEqual(m.finish()[0],PASS)
        metrics=m.metrics()
        for axis in "XYZ":
            self.assertAlmostEqual(metrics["最終維持窓最大"+axis+"偏差_m"],.3)
        self.assertAlmostEqual(metrics["最終維持窓最大距離_m"],.3)

    def test_final_distance_window_start(self):
        # 27秒より前の逸脱は最終窓の合否には使わない。
        m=self.final_case(lambda t:(.5,0,1) if t<27 else ORIGIN)
        self.assertEqual(m.finish()[0],PASS)
        self.assertAlmostEqual(m.metrics()["最終維持窓最大距離_m"],0.)
        # 27秒ちょうどは窓に含む。最後には目標に戻っても不合格。
        m=self.final_case(lambda t:(.5,0,1) if t==27 else ORIGIN)
        self.assertEqual(m.finish()[0],FAIL)
        self.assertAlmostEqual(m.metrics()["最終位置距離_m"],0.)
        self.assertAlmostEqual(m.metrics()["最終維持窓最大距離_m"],.5)

    def test_final_distance_window_end(self):
        # 28秒ちょうどは対象。28秒以降のサンプルで救済しない。
        m=self.final_case(lambda t:(.5,0,1) if t==28 else ORIGIN)
        m.observe(Sample(28.05,ORIGIN,0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],FAIL)
        self.assertAlmostEqual(m.metrics()["最終位置距離_m"],.5)
        self.assertEqual(m.count,561)

    def test_final_distance_missing_window(self):
        cfg=copy.deepcopy(CFG)
        cfg["limits"].update({"final_hold":1.,"final_position":.4,"sample_gap":.1})
        m=Monitor(cfg,0,27,28)
        for i in range(553):
            m.observe(Sample(i/20,ORIGIN,0,0,5),ORIGIN,ORIGIN_WINDOW)
        m.observe(Sample(28.05,ORIGIN,0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish(),(UNKNOWN,"事後ホバリング最終1秒の計測欠落"))
        self.assertEqual(m.metrics()["最終維持判定"],"未完了")

    def test_final_distance_csv_roundtrip(self):
        m=self.final_case(lambda t:(.3,0,1) if t>=27 else ORIGIN)
        status,reason=m.finish()
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            j=Journal(d,CFG,"baseline")
            row,_=j.allocate(tuple(CFG["baseline_xy"]),"探索",1,0)
            j.complete(row,status,reason,m.metrics())
            j=Journal(d,CFG,"baseline",True)
            row=j.rows[0]
            self.assertAlmostEqual(float(row["最終位置距離_m"]),.3)
            self.assertAlmostEqual(float(row["最終維持窓最大距離_m"]),.3)
            self.assertEqual(row["最終維持判定"],"満たす")

    def test_final_settings_validation(self):
        for key,value in (("final_position",0),("final_position",float("inf")),
                          ("final_hold",0),("final_hold",5),
                          ("final_hold",CFG["limits"]["sample_gap"])):
            cfg=copy.deepcopy(CFG)
            cfg["limits"][key]=value
            with self.subTest(key=key,value=value),self.assertRaises(ValueError):
                validate(cfg)

    def test_final_window_not_extended(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        for i in range(540):
            m.observe(Sample(i/20,(0,0,1),0,0,5),ORIGIN,ORIGIN_WINDOW)
        self.assertEqual(m.finish()[0],UNKNOWN)

    def test_flight_state(self):
        m=Monitor(CFG,0,28-CFG["limits"]["final_hold"],28)
        m.observe(Sample(0,(0,0,1),0,0,4),ORIGIN,ORIGIN_WINDOW)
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
            for i in range(CFG["max_retries"]+1):
                self.assertEqual(j.progress(c,"探索")[2],(1,i))
                row,_=j.allocate(c,"探索",1,i)
                j.complete(row,UNKNOWN,"テスト",{})
            self.assertEqual(j.progress(c,"探索"),([UNKNOWN,PENDING,PENDING],UNKNOWN,None))
            j=Journal(d,CFG,"pilot",True)
            self.assertEqual(j.progress(c,"探索"),([UNKNOWN,PENDING,PENDING],UNKNOWN,None))
            self.assertEqual(len(j.rows),CFG["max_retries"]+1)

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
        self.assertEqual(CFG["max_retries"],2)
        self.assertEqual(CFG["startup_attempts"],3)
        for key,value in (("max_retries",-1),("max_retries",1.5),
                          ("startup_attempts",0),("startup_attempts",3.5),
                          ("restart_wait",-1)):
            wrong=copy.deepcopy(CFG)
            wrong[key]=value
            with self.subTest(key=key,value=value),self.assertRaises(ValueError):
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
