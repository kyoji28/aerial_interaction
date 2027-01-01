#!/usr/bin/env python3
"""同一pilot条件の通常速度・高速速度を比較。自動的に等価性を断定しない。"""
import argparse
import csv
import statistics
from pathlib import Path

import yaml
from core import PASS, FAIL, save_yaml


def read_run(path):
    path=Path(path).expanduser().resolve()
    snapshot=yaml.safe_load((path/"experiment_config.yaml").read_text())
    if snapshot["stage"]!="pilot" or snapshot["config"]["simulation"]["gui"]:
        raise ValueError("GUIなし・pilot の実験ディレクトリを指定してください")
    def rows(name):
        with (path/name).open(encoding="utf-8-sig",newline="") as f:
            return list(csv.DictReader(f))
    results=rows("xy_gain_results.csv")
    log=rows("experiment_log.csv")
    if any(r["条件判定"] not in ("採用","除外") for r in results):
        raise ValueError("pilot未完了または判定不能")
    valid=[r for r in log if r["判定"] in (PASS,FAIL)]
    if not valid or any(r["rosbag確認"]!="正常" for r in valid):
        raise ValueError("有効試行の記録品質が確認できない")
    return path,snapshot,results,log


def run():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("normal",type=Path)
    p.add_argument("fast",type=Path)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--approve",action="store_true",help="rosbag・PID・軌道等を自分で比較し確認済みの場合のみ指定")
    p.add_argument("--notes",default="",help="確認した内容と根拠")
    a=p.parse_args()
    n,ns,nr,nl=read_run(a.normal)
    f,fs,fr,fl=read_run(a.fast)
    normal=ns["config"]["simulation"]["speed"]
    fast=fs["config"]["simulation"]["speed"]
    if normal!=1 or fast<=1:
        p.error("通常速度=1、比較速度>1にしてください")
    nc,fc=dict(ns["config"]),dict(fs["config"])
    nc.pop("simulation");fc.pop("simulation")
    if nc!=fc or ns["reference"]!=fs["reference"] or ns["implementation_hash"]!=fs["implementation_hash"]:
        p.error("設定、基準軌道、実装が異なります")
    def keyed(rows):
        return {tuple(r[k] for k in ("XY_Kp","XY_Ki","XY_Kd")):tuple(r[k] for k in ("1回目","2回目","3回目","条件判定")) for r in rows}
    same=keyed(nr)==keyed(fr)
    columns=("最大経路逸脱_m","経路逸脱連続超過最大_s","最大経路投影進捗_m",
             "最大X偏差_m","最大Y偏差_m","最大Z偏差_m","最大傾斜角_deg","最大Yaw誤差_deg",
             "最終位置距離_m","最終維持窓最大距離_m",
             "最終維持窓最大X偏差_m","最終維持窓最大Y偏差_m","最終維持窓最大Z偏差_m",
             "最大計測間隔_s","最大指令遅延_s","計測数","実測リアルタイムファクタ")
    def metrics(rows):
        groups={}
        for r in rows:
            if r["判定"] not in (PASS,FAIL):
                continue
            key="/".join([r["段階"],r["目標XY_Kp"],r["目標XY_Ki"],r["目標XY_Kd"]])
            groups.setdefault(key,[]).append(r)
        out={}
        for key,group in groups.items():
            out[key]={}
            for k in columns:
                vals=[float(r[k]) for r in group if r.get(k) not in ("",None)]
                if vals:
                    out[key][k]={"中央値":statistics.median(vals),"最小":min(vals),"最大":max(vals)}
        return out
    report={"speed":fast,"normal_pilot":str(n),"fast_pilot":str(f),
            "判定一致":same,"通常速度の指標":metrics(nl),"高速の指標":metrics(fl),
            "判定不能・中断数":{"通常速度":sum(r["判定"] not in (PASS,FAIL) for r in nl),
                               "高速":sum(r["判定"] not in (PASS,FAIL) for r in fl)},
            "notes":a.notes,"verified":False}
    if a.approve:
        if not same or not a.notes.strip() or any(report["判定不能・中断数"].values()):
            p.error("判定不一致・判定不能・中断がある、または確認根拠がないため承認できません")
        report["verified"]=True
    if a.out.exists():
        p.error("出力ファイルが既に存在します")
    save_yaml(a.out,report)
    print("判定一致:",same,"／承認:",report["verified"],"／比較レポート:",a.out)

if __name__=="__main__":
    run()
