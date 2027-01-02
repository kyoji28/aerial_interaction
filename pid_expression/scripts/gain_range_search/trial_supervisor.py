"""1試行1環境。起動リトライと飛行リトライを分け、完全終了後だけ次に進む。"""
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

from core import PASS, FAIL, UNKNOWN, now
from lifecycle import Lifecycle
from ros_runner import isolated_environment

HERE=Path(__file__).resolve().parent


class StartupExhausted(RuntimeError):
    """起動上限到達。未評価の条件を残して探索を停止する。"""


class TrialSupervisor:
    def __init__(self,cfg,directory):
        self.cfg=cfg
        self.directory=Path(directory).resolve()
        sim=cfg["simulation"]
        self.life=Lifecycle((sim["master_port"],sim["gazebo_port"]),directory)
        self.last_cleanup=None

    def open(self):
        # 全探索を通して排他ロックと残存プロセス回収用トークンを保持。
        self.life.acquire()
        isolated_environment(self.cfg)
        self.life.activate()

    def close(self):
        self.life.finish()

    def _log(self,trial,attempt,**fields):
        record={"日時":now(),"試行番号":trial,"起動試行番号":attempt,**fields}
        with (self.directory/"startup_attempts.jsonl").open("a",encoding="utf-8") as f:
            f.write(json.dumps(record,ensure_ascii=False)+"\n")
            f.flush()
            os.fsync(f.fileno())

    @staticmethod
    def _interrupt_worker(proc):
        # まず試行プロセスのfinallyに記録停止・Gazebo終了を任せる。
        if proc is not None and proc.poll() is None:
            try:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=100)
            except (ProcessLookupError,subprocess.TimeoutExpired):
                pass

    def _cleanup(self,proc,interrupt=False):
        # 終了操作中に二度目のSIGINT/SIGTERMで中断しない。
        handlers={sig:signal.signal(sig,signal.SIG_IGN) for sig in (signal.SIGINT,signal.SIGTERM)}
        try:
            if interrupt:
                self._interrupt_worker(proc)
            # 例：gzserverが落ち、roslaunchだけが生存しているケースも回収。
            # 自分のトークンを持つプロセスだけ終了。外部プロセスは停止しない。
            self.life.clear_environment()
            if proc is not None:
                proc.wait(timeout=5)
            self.last_cleanup=time.monotonic()
            print("[Gazebo] 全専用プロセスの終了・両ポート解放を確認",flush=True)
        finally:
            for sig,handler in handlers.items():
                signal.signal(sig,handler)

    def _one_attempt(self,trial,attempt,condition):
        if self.last_cleanup is not None:
            delay=self.cfg["restart_wait"]-(time.monotonic()-self.last_cleanup)
            if delay>0:
                print(f"[Gazebo] 次の起動まで {delay:.1f} 秒待機",flush=True)
                time.sleep(delay)
        # 再起動の直前にも確認。他のプロセスのポート使用があれば起動しない。
        from lifecycle import port_available
        if not all(port_available(p) for p in self.life.ports):
            raise RuntimeError("専用ポート使用中：外部プロセスには触れず停止します")
        prefix=self.directory/"process_logs"/f"trial_{trial:04d}_start_{attempt:02d}"
        ready=Path(str(prefix)+".ready.yaml")
        result=Path(str(prefix)+".result.yaml")
        if any(prefix.parent.glob(prefix.name+"*")):
            raise RuntimeError("起動ログ名が既存の試行と重複")
        self._log(trial,attempt,イベント="起動開始")
        proc=None
        reason=""
        interrupted=False
        try:
            command=[sys.executable,str(HERE/"ros_runner.py"),str(self.directory),
                     str(trial),str(attempt),*(str(g) for g in condition)]
            proc=subprocess.Popen(command,stdin=subprocess.DEVNULL,start_new_session=True)
            returncode=proc.wait(timeout=self.cfg["timeout"]["worker_wall"])
            if returncode:
                reason=f"試行プロセス異常終了 (exit={returncode})"
        except subprocess.TimeoutExpired:
            reason="試行プロセス実時間タイムアウト"
            interrupted=True
        except OSError as e:
            reason=f"試行プロセス起動エラー: {e}"
        except KeyboardInterrupt:
            interrupted=True
            self._log(trial,attempt,イベント="手動中断")
            raise
        finally:
            # ここで終了確認に失敗した場合は例外を上げ、次の起動へ進まない。
            try:
                self._cleanup(proc,interrupt=interrupted)
            except Exception as e:
                self._log(trial,attempt,イベント="終了確認失敗",理由=str(e))
                raise
        started=ready.is_file()
        # 子の強制終了・タイムアウト時は結果ファイルの一部を信用しない。
        response=None
        if not reason and result.is_file():
            try:
                candidate=yaml.safe_load(result.read_text(encoding="utf-8"))
                if (not isinstance(candidate,dict) or candidate.get("started") is not started
                        or candidate.get("status") not in (PASS,FAIL,UNKNOWN)
                        or not isinstance(candidate.get("reason"),str)
                        or not isinstance(candidate.get("metrics"),dict)
                        or (not started and candidate.get("status")!=UNKNOWN)):
                    raise ValueError("試行結果の形式不一致")
                response=candidate
            except (OSError,ValueError,yaml.YAMLError) as e:
                reason=f"試行結果読み込み失敗: {e}"
        if response is None:
            response={"started":started,"status":UNKNOWN,
                      "reason":reason or "試行結果ファイルなし","metrics":{}}
        self._log(trial,attempt,イベント="試行終了" if started else "起動失敗",
                  判定=response["status"],理由=response["reason"],終了確認=True)
        return response

    def execute(self,condition,bag):
        """起動失敗は同じ試行番号で繰り返し、飛行開始後はJournalで再試行。"""
        if shutil.disk_usage(self.directory).free < self.cfg["simulation"]["min_free_gb"]*1024**3:
            raise RuntimeError("保存空き容量不足")
        trial=int(bag.stem.rsplit("_",1)[1])
        limit=self.cfg["startup_attempts"]
        for attempt in range(1,limit+1):
            response=self._one_attempt(trial,attempt,condition)
            if response["started"]:
                metrics=response["metrics"]
                metrics["起動試行回数"]=attempt
                # CSVの旧項目は互換用。着陸はしない。
                metrics["復旧方法"]="試行ごとに専用ROS/Gazeboを新規起動"
                return response["status"],response["reason"],metrics
            print(f"[Gazebo] 起動失敗 ({attempt}/{limit}): {response['reason']}",flush=True)
        raise StartupExhausted(f"Gazebo/ROSの起動が{limit}回失敗：{response['reason']}")
