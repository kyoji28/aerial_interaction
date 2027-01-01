"""ROSに依存しない判定、探索計画、CSV記録・再開処理。"""
import ast
import csv
import itertools
import json
import math
import os
import hashlib
from pathlib import Path
from dataclasses import dataclass, field
from datetime import datetime

import yaml

PASS, FAIL, UNKNOWN, RUNNING, INTERRUPTED = "合格", "不合格", "判定不能", "実行中", "中断"
ACCEPTED, REJECTED, PENDING = "採用", "除外", "未試行"
FIELDS = [
    "実験番号", "段階", "試行番号", "繰り返し番号", "再試行番号",
    "目標XY_Kp", "目標XY_Ki", "目標XY_Kd", "反映XY_Kp", "反映XY_Ki", "反映XY_Kd",
    "反映Z_Kp", "反映Z_Ki", "反映Z_Kd", "固定制御設定", "開始日時", "終了日時",
    "判定", "理由", "rosbag", "rosbag確認", "最大X偏差_m", "最大Y偏差_m", "最大Z偏差_m",
    "最大傾斜角_deg", "最大Yaw誤差_deg", "連続超過最大秒", "閾値超過詳細",
    "最終X偏差_m", "最終Y偏差_m", "最終Z偏差_m", "最終維持判定",
    "最大計測間隔_s", "最大指令遅延_s", "計測数", "事前PID項", "事前ホバリング実測",
    "実測リアルタイムファクタ", "速度設定", "GUI", "復旧方法", "着陸結果", "設定Z_Kp", "設定Z_Ki", "設定Z_Kd", "ゲイン反映時刻_sim_s", "軌道開始時刻_sim_s", "評価終了時刻_sim_s", "最終維持窓最大X偏差_m", "最終維持窓最大Y偏差_m", "最終維持窓最大Z偏差_m", "rosbag品質", "実行ステータス"
]
SUMMARY_FIELDS = ["XY_Kp","XY_Ki","XY_Kd","1回目","2回目","3回目","条件判定","試行番号一覧","合格回数","不合格回数","判定不能実行回数"]


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def atomic(path, writer):
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    with tmp.open("w", encoding="utf-8-sig" if path.suffix == ".csv" else "utf-8", newline="") as f:
        writer(f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    fd = os.open(str(path.parent), os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def save_yaml(path, obj):
    atomic(path, lambda f: yaml.safe_dump(obj, f, allow_unicode=True, sort_keys=False))


def save_csv(path, columns, rows):
    def write(f):
        w = csv.DictWriter(f, fieldnames=columns, extrasaction="raise")
        w.writeheader()
        w.writerows(rows)
    atomic(path, write)


def grid(cfg):
    return list(itertools.product(*(cfg["candidates"][k] for k in ("kp", "ki", "kd"))))


def conditions(cfg, stage):
    if stage == "baseline":
        return [tuple(cfg["baseline_xy"])]
    if stage == "pilot":
        return list(dict.fromkeys([tuple(cfg["baseline_xy"])] + [tuple(x) for x in cfg["pilot_xy"]]))
    if stage == "full":
        return grid(cfg)
    raise ValueError(stage)


def validate(cfg):
    for key, maxval in zip(("kp", "ki", "kd"), (50, 20, 50)):
        vals = cfg["candidates"][key]
        if not vals or len(set(vals)) != len(vals) or not all(math.isfinite(x) and 0 <= x <= maxval for x in vals):
            raise ValueError("候補値がPID.cfgの許容範囲外: " + key)
    for vals in [cfg["baseline_xy"], cfg["baseline_z"], cfg["baseline_roll_pitch"], cfg["baseline_yaw"]] + cfg["pilot_xy"]:
        if len(vals) != 3 or any(not math.isfinite(v) or not 0 <= v <= m for v,m in zip(vals,(50,20,50))):
            raise ValueError("基準値またはpilotの値が範囲外")
    if cfg["repetitions"] != 3 or cfg["max_retries"] != 1:
        raise ValueError("仕様は有効試行3回、判定不能時は初回を含め最大2回（max_retries: 1）")
    if not math.isfinite(cfg["simulation"]["speed"]) or cfg["simulation"]["speed"] < 1:
        raise ValueError("速度は有限の1以上にしてください")
    if cfg["simulation"]["gui"] and cfg["simulation"]["speed"] != 1:
        raise ValueError("高速はGUIなしで検証してください")
    for group in ("hover","timeout"):
        if any(not isinstance(v,(float,int)) or not math.isfinite(v) or v <= 0 for v in cfg[group].values()):
            raise ValueError("閾値が不正: "+group)
    l = cfg["limits"]
    values = l["position"] + [v for k,v in l.items() if k != "position"]
    if len(l["position"]) != 3 or any(not math.isfinite(v) or v <= 0 for v in values):
        raise ValueError("判定閾値が不正")
    if l["final_hold"] >= 5 or l["sample_gap"] >= l["exceed_seconds"]:
        raise ValueError("維持時間または計測間隔が不正")
    if cfg["simulation"]["physics_step"] != .001:
        raise ValueError("物理刻みは既存worldの0.001秒を維持")


def load_reference(path):
    """既存asym_loop_3d.pyの定数を読み取る。ROS未起動でも計画作成可能。"""
    src = Path(path).read_bytes()
    tree = ast.parse(src)
    wanted = {"WAYPOINTS","WAYPOINT_INTERVAL","PRE_HOVER_S","POST_HOVER_S","MAX_STEP"}
    vals = {}
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Name) and t.id in wanted:
                    vals[t.id] = ast.literal_eval(node.value)
    wp = [list(p) for p in vals["WAYPOINTS"]]
    if len(wp) != 12 or wp[0] != [0,0,0] or wp[-1] != [0,0,0] or any(len(p)!=3 or not all(map(math.isfinite,p)) for p in wp):
        raise ValueError("基準軌道が決定仕様と異なる")
    if (vals["WAYPOINT_INTERVAL"],vals["PRE_HOVER_S"],vals["POST_HOVER_S"]) != (2,1,5):
        raise ValueError("基準軌道の時間が決定仕様と異なる")
    if any(max(abs(x-y) for x,y in zip(a,b)) >= vals["MAX_STEP"] for a,b in zip(wp,wp[1:])):
        raise ValueError("隣接Waypointの変位が上限以上")
    return {"waypoints": wp, "interval": 2., "pre": 1., "post": 5.,
            "sha256": hashlib.sha256(src).hexdigest()}


def angle_error(q):
    """基準Baselink=worldの水平・yaw0。四元数は x,y,z,w。"""
    n = math.sqrt(sum(x*x for x in q))
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError("無効な姿勢")
    x,y,z,w = (v/n for v in q)
    tilt = math.acos(max(-1., min(1., 1.-2.*(x*x+y*y))))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return tilt, abs(yaw)


def world_vector(q, v):
    n = math.sqrt(sum(x*x for x in q))
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError("無効な四元数")
    x,y,z,w = [a/n for a in q]
    a,b,c = v
    tx,ty,tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


@dataclass
class Sample:
    t: float
    pos: tuple
    tilt: float
    yaw: float
    state: int
    vel: tuple = (0.,0.,0.)
    omega: tuple = (0.,0.,0.)
    joints: dict = field(default_factory=dict)


def hover_details(s, cfg):
    """従来と同じ各軸閾値を使用し、判定値・閾値・未達項目を返す。"""
    h = cfg["hover"]
    metrics = {}
    def add(name, value, limit):
        metrics[name] = {"value": value, "limit": limit,
                         "ok": value is not None and math.isfinite(value) and value <= limit}
    metrics["飛行状態"] = {"value": s.state, "limit": 5, "ok": s.state == 5}
    for axis, actual, target in zip("xyz", s.pos, cfg["origin"]):
        add("位置偏差_"+axis, abs(actual-target), h["position"])
    add("傾斜角", s.tilt, h["angle"])
    add("Yaw誤差", s.yaw, h["angle"])
    for axis, value in zip("xyz", s.vel):
        add("並進速度_"+axis, abs(value), h["velocity"])
    for axis, value in zip("xyz", s.omega):
        add("角速度_"+axis, abs(value), h["angular_velocity"])
    for key, target in cfg["joints"].items():
        add(key, abs(s.joints[key]-target) if key in s.joints else None, h["joint"])
    return metrics


def hover_ok(s, cfg):
    return all(v["ok"] for v in hover_details(s, cfg).values())


class Hold:
    def __init__(self, gap, duration):
        self.gap, self.duration = gap,duration
        self.since = self.last = None

    def observe(self, t, ok):
        if not ok or (self.last is not None and not 0 <= t-self.last <= self.gap):
            self.since = None
        self.last = t
        if ok and self.since is None:
            self.since = t
        return ok and t-self.since >= self.duration - 1e-9


class Monitor:
    """全受信サンプルで閾値・持続時間・最終窓を比較。欠測は不合格と区別。"""
    def __init__(self, cfg, start, final_start, end):
        self.l = cfg["limits"]
        self.start, self.final_start, self.end = start, final_start, end
        self.last = None
        self.maxima = [0.]*5
        self.since = [None]*5
        self.longest = [0.]*5
        self.crossings = [[] for _ in range(5)]
        self.final_max = [0.]*3
        self.final_count = self.count = 0
        self.final_first = self.final_last = None
        self.max_gap = 0.
        self.last_error = None
        self.status = None
        self.reason = ""
        self.thresholds = self.l["position"] + [math.radians(self.l["angle_deg"])]*2

    def stop(self, status, reason):
        if self.status is None:
            self.status, self.reason = status, reason

    def observe(self, s, target):
        if self.status is not None:
            return
        if s.t < self.start:
            return
        if self.last is not None and s.t == self.last:
            return
        if self.last is not None:
            gap = s.t-self.last
            self.max_gap = max(self.max_gap,gap)
            if gap < 0 or gap > self.l["sample_gap"]+1e-9:
                self.stop(UNKNOWN, f"計測時刻不連続: {gap:.3f}秒")
                return
        elif s.t-self.start > self.l["sample_gap"]:
            self.stop(UNKNOWN,"事前ホバリング開始時の計測欠落")
            return
        error = [abs(a-b) for a,b in zip(s.pos,target)] + [s.tilt,s.yaw]
        if not all(map(math.isfinite,error)):
            self.stop(UNKNOWN,"計測値が非有限")
            return
        self.last, self.last_error = s.t, error
        self.count += 1
        if s.pos[2] <= 0:
            self.stop(FAIL,"CoGが地面以下に到達")
            return
        if s.state != 5:
            self.stop(FAIL, f"飛行状態異常: {s.state}")
            return
        for i, (e,lim) in enumerate(zip(error,self.thresholds)):
            self.maxima[i] = max(self.maxima[i],e)
            if e > lim:
                if self.since[i] is None:
                    self.since[i] = s.t
                    self.crossings[i].append([round(s.t-self.start,6), None])
                dt = s.t-self.since[i]
                self.longest[i] = max(self.longest[i],dt)
                if dt+1e-9 >= self.l["exceed_seconds"]:
                    self.stop(FAIL, ["X偏差","Y偏差","Z偏差","傾斜角","Yaw誤差"][i]+"連続超過")
            else:
                if self.since[i] is not None:
                    self.crossings[i][-1][1] = round(s.t-self.start,6)
                self.since[i] = None
        if self.final_start <= s.t <= self.end:
            self.final_count += 1
            if self.final_first is None:
                self.final_first = s.t
            self.final_last = s.t
            self.final_max = [max(a,b) for a,b in zip(self.final_max,error[:3])]

    def finish(self):
        if self.status is not None:
            return self.status,self.reason
        gap = self.l["sample_gap"]
        if (self.final_first is None or self.final_first-self.final_start > gap or
                self.end-self.final_last > gap or self.final_count < 2):
            self.stop(UNKNOWN,"事後ホバリング最終2秒の計測欠落")
        elif max(self.final_max) > self.l["final_position"]:
            self.stop(FAIL,"最終位置維持条件を満たさない")
        else:
            self.stop(PASS,"全判定条件を満たした")
        return self.status,self.reason

    def metrics(self):
        d = dict(zip(FIELDS[21:26], self.maxima[:3]+[math.degrees(x) for x in self.maxima[3:]]))
        d.update({"連続超過最大秒":max(self.longest),"閾値超過詳細":json.dumps(self.crossings),
                  "最大計測間隔_s":self.max_gap,"計測数":self.count})
        if self.final_count:
            d.update(dict(zip(("最終維持窓最大X偏差_m","最終維持窓最大Y偏差_m","最終維持窓最大Z偏差_m"),self.final_max)))
            d.update(dict(zip(("最終X偏差_m","最終Y偏差_m","最終Z偏差_m"),self.last_error[:3])))
            d["最終維持判定"] = "満たす" if self.status == PASS else ("満たさない" if max(self.final_max)>self.l["final_position"] else "未完了")
        return d


class Journal:
    def __init__(self, directory, cfg, stage, resume=False):
        self.directory=Path(directory)
        self.cfg,self.stage=cfg,stage
        self.path=self.directory/"experiment_log.csv"
        self.rows=[]
        self.index={}
        if resume and self.path.exists():
            with self.path.open(encoding="utf-8-sig",newline="") as f:
                reader=csv.DictReader(f)
                if reader.fieldnames != FIELDS:
                    raise ValueError("ログ形式が一致しない")
                self.rows=list(reader)
            for row in self.rows:
                if row["判定"] == RUNNING:
                    row.update({"判定":INTERRUPTED,"理由":"中断から再開","終了日時":now(),"実行ステータス":"中断"})
        for row in self.rows:
            self.index.setdefault((row["段階"],tuple(float(row[k]) for k in FIELDS[5:8])),[]).append(row)
        self.flush()

    def matching(self, condition, phase):
        return self.index.get((phase,tuple(condition)),[])

    def progress(self, condition, phase):
        rows=self.matching(condition,phase)
        results=[]
        next_attempt=None
        stopped=False
        for rep in range(1,4):
            selected=[r for r in rows if int(r["繰り返し番号"])==rep]
            valid=[r for r in selected if r["判定"] in (PASS,FAIL)]
            if valid:
                if len(valid)!=1 or stopped:
                    raise ValueError("ログに重複した有効試行")
                result=valid[0]["判定"]
                results.append(result)
                if result==FAIL:
                    stopped=True
                continue
            count=sum(r["判定"]==UNKNOWN for r in selected)
            if count>=self.cfg["max_retries"]+1:
                results.append(UNKNOWN)
                stopped=True
            else:
                results.append(PENDING)
                if not stopped and next_attempt is None:
                    next_attempt=(rep,count)
                stopped=True
        status=REJECTED if FAIL in results else UNKNOWN if UNKNOWN in results else ACCEPTED if results==[PASS]*3 else PENDING
        if status!=PENDING:
            next_attempt=None
        return results,status,next_attempt

    def allocate(self, condition, phase, rep, retry):
        max_id=max([int(r["試行番号"]) for r in self.rows]+[0])
        bagdir=self.directory/"rosbag"
        while True:
            max_id+=1
            bag=bagdir/f"trial_{max_id:04d}.bag"
            if not bag.exists() and not Path(str(bag)+".active").exists():
                break
        row=dict(zip(FIELDS[5:8],condition))
        row.update({"実験番号":self.directory.name,"段階":phase,"試行番号":str(max_id),
                    "繰り返し番号":str(rep),"再試行番号":str(retry),"開始日時":now(),"判定":RUNNING,
                    "rosbag":str(bag.relative_to(self.directory)),"実行ステータス":"実行中","速度設定":self.cfg["simulation"]["speed"],
                    "GUI":"あり" if self.cfg["simulation"]["gui"] else "なし"})
        row.update(dict(zip(("設定Z_Kp","設定Z_Ki","設定Z_Kd"),self.cfg["baseline_z"])))
        self.rows.append(row)
        self.index.setdefault((phase,tuple(condition)),[]).append(row)
        self.flush()
        return row,bag

    def complete(self,row,status,reason,metrics):
        row.update(metrics)
        row.update({"判定":status,"理由":reason,"終了日時":now(),
                    "実行ステータス":"中断" if status==INTERRUPTED else "完了"})
        self.flush()

    def flush(self):
        save_csv(self.path,FIELDS,self.rows)
        summaries=[]
        for c in conditions(self.cfg,self.stage):
            results,status,_=self.progress(c,"探索")
            summaries.append(dict(zip(SUMMARY_FIELDS,list(c)+results+[status,
                ";".join(str(r["試行番号"]) for r in self.matching(c,"探索")),
                results.count(PASS),results.count(FAIL),sum(r["判定"]==UNKNOWN for r in self.matching(c,"探索"))])))
        save_csv(self.directory/"xy_gain_results.csv",SUMMARY_FIELDS,summaries)
        save_csv(self.directory/"accepted_xy_gain_combinations.csv",SUMMARY_FIELDS,
                 [r for r in summaries if r["条件判定"]==ACCEPTED])
