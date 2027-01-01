"""実験名・ログ簡潔化のテスト（ROS不要）。"""
import copy
import contextlib
import io
import json
import sys
import tempfile
import unittest
from datetime import datetime
from pathlib import Path
from unittest.mock import patch

import yaml
from core import Sample
from ros_runner import Session, HoverTimeout
from run_search import cli, create_run_directory, experiment_label

CFG=yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())


class PresentationTests(unittest.TestCase):
    def test_meaningful_names_and_collision(self):
        cfg=copy.deepcopy(CFG)
        with tempfile.TemporaryDirectory() as tmp:
            cfg["output_root"]=tmp
            at=datetime(2026,12,22,14,45,8)
            first=create_run_directory(cfg,"baseline",started=at)
            self.assertEqual(first.parent.name,"2026-12-22")
            self.assertEqual(first.name,"pid_range_search_xy_baseline_gui_1x_144508")
            (first/"keep.txt").write_text("既存")
            second=create_run_directory(cfg,"baseline",started=at)
            self.assertEqual(second.name,first.name+"_02")
            self.assertEqual((first/"keep.txt").read_text(),"既存")
            cfg["simulation"].update({"gui":False,"speed":1.5})
            pilot=create_run_directory(cfg,"pilot","速度 比較",at)
            self.assertEqual(pilot.name,"pid_range_search_xy_pilot_headless_1.5x_144508_速度_比較")
            full=create_run_directory(cfg,"full",started=at)
            self.assertEqual(full.name,"pid_range_search_xy_full_headless_1.5x_144508")

    def test_label_safety(self):
        self.assertEqual(experiment_label("閾値 変更後"),"閾値_変更後")
        for value in ("../outside","/tmp","a/b","", "a"*41):
            with self.assertRaises(ValueError):
                experiment_label(value)

    def test_startup_removes_unrequested_fields(self):
        fake_ref={"pre":1.,"post":5.,"interval":2.,"waypoints":[(0,0,0)]*12}
        f=io.StringIO()
        with patch.object(sys,"argv",["run_search.py","--stage","baseline","--gui","on","--plan"]), \
             patch("run_search.load_reference",return_value=fake_ref),contextlib.redirect_stdout(f):
            self.assertEqual(cli(),0)
        msg=f.getvalue()
        self.assertIn("基準条件確認 (baseline)",msg)
        self.assertIn("探索条件: 1",msg)
        for text in ("最大有効試行","判定不能時の実行上限","基準ホバリング角速度上限"):
            self.assertNotIn(text,msg)

    def _hover(self, violation_until=0., timeout=30.):
        cfg=copy.deepcopy(CFG)
        cfg["timeout"]["hover"]=timeout
        f=io.StringIO()
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            session=Session(cfg,d)
            current=[-.05]
            def clock():
                current[0]+=0.05
                return current[0]
            def sample():
                return Sample(current[0],(0.,0.,1.),0.,
                              .20 if current[0]<=violation_until and violation_until>0 else 0.,
                              5,joints=cfg["joints"])
            session.clock=clock
            session.sample=sample
            session.drain=lambda:[sample()]
            with patch("ros_runner.time.sleep"),contextlib.redirect_stdout(f):
                try:
                    session.wait_hover("基準ホバリング")
                    failed=False
                except HoverTimeout:
                    failed=True
            rows=[json.loads(line) for line in (d/"hover_diagnostics.jsonl").read_text().splitlines()]
            self.assertTrue(rows)
            self.assertIn("判定値",rows[-1])
            self.assertIn("実測",rows[-1])
            return f.getvalue(),rows,failed

    def test_quiet_hover_success(self):
        out,rows,failed=self._hover()
        self.assertFalse(failed)
        self.assertEqual(out.splitlines(),["[基準ホバリング] 開始","[基準ホバリング] 成立"])
        self.assertGreaterEqual(rows[-1]["連続成立秒"],1.0)

    def test_hover_logs_only_failed_metrics(self):
        out,rows,failed=self._hover(violation_until=2.2)
        self.assertFalse(failed)
        self.assertIn("未達",out)
        self.assertIn("Yaw誤差",out)
        self.assertNotIn("未達: なし",out)
        self.assertNotIn("CoG位置=",out)
        self.assertNotIn("制御器の位置目標=",out)
        self.assertNotIn("並進速度_x=",out)
        self.assertTrue(out.endswith("[基準ホバリング] 成立\n"))
        self.assertGreaterEqual(rows[-1]["未達回数"]["Yaw誤差"],1)

    def test_hover_timeout_summary(self):
        out,rows,failed=self._hover(violation_until=10.,timeout=3.)
        self.assertTrue(failed)
        self.assertIn("タイムアウト",out)
        self.assertIn("Yaw誤差",out)
        self.assertNotIn("] 成立",out)
        self.assertTrue(rows[-1]["未達回数"]["Yaw誤差"]>0)


if __name__=="__main__":
    unittest.main()
