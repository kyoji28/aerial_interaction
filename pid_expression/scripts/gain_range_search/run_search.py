#!/usr/bin/env python3
"""基準確認→少数条件→XY粗探索。実機には接続しない。"""
import argparse
import fcntl
import hashlib
import json
import re
from pathlib import Path
import shutil
import signal
import sys
from datetime import datetime

import yaml

from core import (Journal,validate,grid,conditions,load_reference,save_yaml,
                  PASS,FAIL,UNKNOWN,ACCEPTED,INTERRUPTED)

HERE=Path(__file__).resolve().parent
REFERENCE=HERE.parent/"trajectory"/"asym_loop_3d.py"


def read_yaml(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def fingerprint(cfg):
    return hashlib.sha256(json.dumps(cfg,ensure_ascii=False,sort_keys=True).encode()).hexdigest()


def implementation_hash():
    h=hashlib.sha256()
    for name in ("core.py","ros_runner.py","ros_rpc.py","run_search.py","lifecycle.py"):
        h.update((HERE/name).read_bytes())
    return h.hexdigest()


STAGE_NAMES={"baseline":"基準条件確認","pilot":"少数条件探索","full":"XY粗探索"}


def experiment_label(value):
    """任意の実験メモをファイル名の安全な一要素にする。"""
    if value is None:
        return None
    value=re.sub(r"\s+","_",value.strip())
    if not re.fullmatch(r"[\w-]{1,40}",value) or len(value.encode("utf-8"))>120:
        raise ValueError("実験名は40文字以内の英数字・日本語・_・-を指定してください（空白は_に置換）")
    return value


def speed_label(speed):
    return f"{float(speed):g}x"


def create_run_directory(cfg,stage,label=None,started=None):
    """探索段階・GUI・設定速度・時刻・任意の実験名を保存先に含める。"""
    started=started or datetime.now().astimezone()
    label=experiment_label(label)
    if stage not in STAGE_NAMES:
        raise ValueError("不明な探索段階")
    gui="gui" if cfg["simulation"]["gui"] else "headless"
    speed=speed_label(cfg["simulation"]["speed"])
    base=f"pid_range_search_xy_{stage}_{gui}_{speed}_{started:%H%M%S}"
    if label:
        base+="_"+label
    parent=Path(cfg["output_root"]).expanduser()/started.strftime("%Y-%m-%d")
    parent.mkdir(parents=True,exist_ok=True)
    # 同一時刻・名前でも既存結果を上書きしない。競合時は連番。
    for index in range(1,10000):
        directory=parent/(base if index==1 else f"{base}_{index:02d}")
        try:
            directory.mkdir(exist_ok=False)
            return directory
        except FileExistsError:
            continue
    raise RuntimeError("実験フォルダ名を確保できません")


def cli():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config",type=Path)
    p.add_argument("--trajectory",type=Path,default=REFERENCE,help="既存asym_loop_3d.pyのパス")
    p.add_argument("--stage",choices=("baseline","pilot","full"))
    p.add_argument("--plan",action="store_true",help="ROSを起動せず探索計画だけ表示")
    p.add_argument("--gui",choices=("on","off"))
    p.add_argument("--speed",type=float)
    p.add_argument("--resume",type=Path,help="実験ディレクトリを指定")
    p.add_argument("--label",help="実験内容の任意の名前（例: ホバリング閾値確認）")
    p.add_argument("--confirm-full",action="store_true",help="pilotとRViz確認後にのみ指定")
    p.add_argument("--validated-speed",type=Path,help="GUIなし・通常速度との比較確認結果YAML")
    args=p.parse_args()
    if args.resume:
        if any(x is not None for x in (args.config,args.stage,args.gui,args.speed,args.validated_speed,args.label)):
            p.error("再開時は既存設定を使用します。設定変更には新規実験が必要です")
        snapshot=read_yaml(args.resume/"experiment_config.yaml")
        cfg,stage=snapshot["config"],snapshot["stage"]
        ref=load_reference(args.trajectory)
        if snapshot["config_hash"]!=fingerprint(cfg) or ref!=snapshot["reference"] or snapshot["implementation_hash"]!=implementation_hash():
            p.error("保存した設定・軌道・実装のハッシュが一致しません")
        directory=args.resume.resolve()
    else:
        try:
            label=experiment_label(args.label)
        except ValueError as e:
            p.error(str(e))
        cfg=read_yaml(args.config or HERE/"config.yaml")
        if args.gui is not None:
            cfg["simulation"]["gui"]=args.gui=="on"
        if args.speed is not None:
            cfg["simulation"]["speed"]=args.speed
        stage=args.stage or "baseline"
        validate(cfg)
        ref=load_reference(args.trajectory)
        directory=None
        snapshot={"config":cfg,"stage":stage,"config_hash":fingerprint(cfg),
                  "reference":ref,"implementation_hash":implementation_hash(),
                  "record_topics":["/dragon/uav/nav","/dragon/uav/cog/odom","/dragon/flight_state",
                                   "/dragon/debug/pose/pid","/dragon/joint_states","/dragon/uav/baselink/odom","/tf","/tf_static"]}
    validate(cfg)
    cs=conditions(cfg,stage)
    gui="あり" if cfg["simulation"]["gui"] else "なし"
    print(f"段階: {STAGE_NAMES[stage]} ({stage})／探索条件: {len(cs)}／GUI: {gui}／速度設定: {speed_label(cfg['simulation']['speed'])}")
    if args.plan:
        print(f"XY全組合せ: {len(grid(cfg))}／軌道時間: {ref['pre']+(len(ref['waypoints'])-1)*ref['interval']+ref['post']} シミュレーション秒")
        print("候補:",cfg["candidates"])
        print("最初の条件:",cs[:5])
        return 0
    if stage=="full" and not args.resume:
        if not args.confirm_full:
            p.error("全探索は基準・pilot・RViz確認後、--confirm-full を明示してください")
        if cfg["simulation"]["speed"]>1:
            # 自動的に最大速度にはしない。比較の記録を要求する。
            if args.validated_speed is None:
                p.error("高速全探索には比較検証YAML --validated-speed が必要")
            evidence=read_yaml(args.validated_speed)
            if evidence.get("speed")!=cfg["simulation"]["speed"] or evidence.get("verified") is not True or evidence.get("判定一致") is not True:
                p.error("比較検証済み速度が一致しません")
            result_sets=[]
            for name,speed in (("normal_pilot",1.0),("fast_pilot",cfg["simulation"]["speed"])):
                path=Path(evidence[name]).expanduser()
                recorded=read_yaml(path/"experiment_config.yaml")
                if recorded["stage"]!="pilot" or recorded["config"]["simulation"]["speed"]!=speed or recorded["reference"]!=ref:
                    p.error(name+"の実験条件が一致しない")
                # ゲイン、判定条件、軌道、実装は同一。GUIは高速側だけoffを必須とする。
                a,b=dict(recorded["config"]),dict(cfg)
                a.pop("simulation"); b.pop("simulation")
                if a!=b or recorded["implementation_hash"]!=implementation_hash():
                    p.error(name+"の設定または実装が一致しない")
                if recorded["config"]["simulation"]["gui"]:
                    p.error(name+"の比較はどちらもGUIなしで実施")
                import csv
                with (path/"xy_gain_results.csv").open(encoding="utf-8-sig") as f:
                    results=list(csv.DictReader(f))
                if len(results)!=len(conditions(cfg,"pilot")) or any(r["条件判定"] not in ("採用","除外") for r in results):
                    p.error(name+"のpilotが未完了または判定不能")
                if not any(r["条件判定"]=="採用" for r in results):
                    p.error(name+"で採用条件がない")
                result_sets.append({tuple(r[k] for k in ("XY_Kp","XY_Ki","XY_Kd")):tuple(r[k] for k in ("1回目","2回目","3回目","条件判定")) for r in results})
            if result_sets[0]!=result_sets[1]:
                p.error("通常速度と高速の判定結果が異なります")
            # 比較結果・根拠を不変の設定に保存する。自動等価性の証明ではない。
            if not str(evidence.get("notes","")).strip():
                p.error("比較検証の根拠 notes が必要")
            snapshot["speed_validation"]=evidence
    if directory is None:
        started=datetime.now().astimezone()
        directory=create_run_directory(cfg,stage,label,started)
        snapshot.update({"experiment_name":directory.name,"label":label,"started_at":started.isoformat(timespec="seconds")})
        save_yaml(directory/"experiment_config.yaml",snapshot)
        shutil.copy2(args.trajectory,directory/"reference_asym_loop_3d.py")
    print("保存先:",directory,flush=True)
    for name in ("rosbag","process_logs"):
        (directory/name).mkdir(exist_ok=True)
    # 同時再開・二重起動を防ぐ。
    with (directory/".lock").open("a") as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            p.error("この実験は既に実行されています")
        return run(cfg,stage,cs,directory,ref,bool(args.resume))


def run(cfg,stage,cs,directory,ref,resume):
    from ros_runner import Session,EnvironmentError_
    journal=Journal(directory,cfg,stage,resume)
    session=Session(cfg,directory)
    running=None
    old_term=signal.getsignal(signal.SIGTERM)
    def stop_requested(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop_requested)
    try:
        session.start()

        def evaluate(c,phase):
            nonlocal running
            while True:
                _,status,next_attempt=journal.progress(c,phase)
                if next_attempt is None:
                    print(f"[条件結果] XY: Kp={c[0]}, Ki={c[1]}, Kd={c[2]} → {status}",flush=True)
                    return status
                rep,retry=next_attempt
                running,bag=journal.allocate(c,phase,rep,retry)
                retry_text=f"（再試行{retry}回目）" if retry else ""
                display_phase="基準条件確認" if stage=="baseline" or phase=="基準確認" else "探索"
                print(f"\n試行{running['試行番号']} | {display_phase} | XY: Kp={c[0]}, Ki={c[1]}, Kd={c[2]} | {rep}回目{retry_text}",flush=True)
                status,reason,metrics,restart=session.execute(c,bag,ref)
                journal.complete(running,status,reason,metrics)
                running=None
                print(f"[判定] {status}：{reason}",flush=True)
                if restart:
                    # 基準条件が不成立で打ち切り確定した場合は、追加の復旧飛行をせず終了処理へ。
                    _,terminal_status,next_attempt=journal.progress(c,phase)
                    if (stage=="baseline" or phase=="基準確認") and next_attempt is None and terminal_status!=ACCEPTED:
                        print("基準条件の実行上限または不合格に到達したため、再起動せず終了します。",flush=True)
                        return terminal_status
                    # 一回の自動再起動で復旧しない場合、保存済みログを残して停止。
                    session.restart()
                    # ライフサイクル自体が復旧したことをホバリングまで確認する。
                    try:
                        session.prepare()
                        session.land()
                    except (EnvironmentError_,RuntimeError,ValueError) as e:
                        raise EnvironmentError_("再起動後の基準飛行復旧に失敗: "+str(e)) from e
                    # 高速時の計測・記録・時刻異常は原因確認を優先して停止。
                    if status==UNKNOWN and cfg["simulation"]["speed"]>1:
                        raise EnvironmentError_("高速実行の判定不能。原因確認後に再開してください")
        # baseline段階ではその3回を採用判定一覧に直接記録する。
        baseline=tuple(cfg["baseline_xy"])
        baseline_phase="探索" if stage=="baseline" else "基準確認"
        if evaluate(baseline,baseline_phase)!=ACCEPTED:
            print("基準ゲインが3回合格していないため探索を停止。設定・ログを確認してください。",file=sys.stderr)
            return 2
        if stage!="baseline":
            for c in cs:
                # 基準確認と探索の行は分離。探索条件の試行も独立に3回実施。
                evaluate(tuple(c),"探索")
        print("完了:",directory,flush=True)
        return 0
    except KeyboardInterrupt:
        if running is not None:
            journal.complete(running,INTERRUPTED,"手動中断",{})
        print("中断しました。--resume で再開してください。",flush=True)
        return 130
    except Exception as e:
        if running is not None:
            journal.complete(running,UNKNOWN,"実行環境異常: "+str(e),{})
        print("停止:",e,file=sys.stderr,flush=True)
        return 2
    finally:
        try:
            clean=session.close()
        finally:
            signal.signal(signal.SIGTERM,old_term)
        if not clean:
            # 正常終了として報告せず、残存プロセス回収用の所有記録を保持する。
            return 2


if __name__=="__main__":
    sys.exit(cli())
