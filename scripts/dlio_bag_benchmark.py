#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import csv
import json
import math
import os
import re
import subprocess
import threading
import time
from collections import defaultdict
from datetime import datetime

import rospy
import rosnode
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Int16

try:
    import psutil
    HAS_PSUTIL = True
except Exception:
    HAS_PSUTIL = False


class BenchmarkState:
    def __init__(self):
        self.lock = threading.Lock()

        self.counts = {"odom": 0, "deskewed": 0, "path": 0}
        self.total_counts = {"odom": 0, "deskewed": 0, "path": 0}

        self.latest_pool = {
            "PublishPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
            "ObsPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
            "SubmapPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
        }

        self.max_pool = {
            "PublishPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
            "ObsPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
            "SubmapPool": {"enqueued": 0, "rejected": 0, "dropped": 0, "block_timeout": 0, "peak_depth": 0},
        }

        # weighted timing accumulators by n
        self.timing_weighted_sum = {
            "publish": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
            "observe": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
            "submap": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
        }

        self.latest_timing = {
            "publish": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
            "observe": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
            "submap": {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0},
        }

    def reset_for_new_run(self):
        with self.lock:
            self.counts = {"odom": 0, "deskewed": 0, "path": 0}
            self.total_counts = {"odom": 0, "deskewed": 0, "path": 0}
            for k in self.latest_pool:
                for kk in self.latest_pool[k]:
                    self.latest_pool[k][kk] = 0
                    self.max_pool[k][kk] = 0
            for k in self.latest_timing:
                self.latest_timing[k] = {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0}
                self.timing_weighted_sum[k] = {"queue_wait": 0.0, "exec": 0.0, "e2e": 0.0, "n": 0}


POOL_RE = re.compile(
    r"\[DLIO\]\[(PublishPool|ObsPool|SubmapPool)\].*?enqueued=\s*(\d+).*?"
    r"rejected=\s*(\d+).*?dropped=\s*(\d+).*?block_timeout=\s*(\d+).*?peak_depth=\s*(\d+)"
)

TIMING_RE = re.compile(
    r"\[DLIO\]\[Timing\]\[(publish|observe|submap)\].*?avg_queue_wait=([\d\.]+)\s*ms.*?"
    r"avg_exec=([\d\.]+)\s*ms(?:.*?avg_e2e=([\d\.]+)\s*ms)?\s*n=(\d+)"
)


class BagBench:
    def __init__(self):
        self.state = BenchmarkState()
        self.start_time = time.time()
        self.proc_ref = None
        self.dlio_proc = None
        self.mission_topic = rospy.get_param("~mission_topic", "/state_machine/mission")
        self.mission_value = int(rospy.get_param("~mission_value", 1))
        self.mission_pub = rospy.Publisher(self.mission_topic, Int16, queue_size=2, latch=True)

        rospy.Subscriber("/dlio/odom_node/odom", Odometry, self._cb_odom, queue_size=100)
        rospy.Subscriber("/dlio/odom_node/pointcloud/deskewed", PointCloud2, self._cb_deskewed, queue_size=20)
        rospy.Subscriber("/dlio/odom_node/path", Path, self._cb_path, queue_size=20)
        rospy.Subscriber("/rosout", Log, self._cb_rosout, queue_size=200)

    def _cb_odom(self, _msg):
        with self.state.lock:
            self.state.counts["odom"] += 1
            self.state.total_counts["odom"] += 1

    def _cb_deskewed(self, _msg):
        with self.state.lock:
            self.state.counts["deskewed"] += 1
            self.state.total_counts["deskewed"] += 1

    def _cb_path(self, _msg):
        with self.state.lock:
            self.state.counts["path"] += 1
            self.state.total_counts["path"] += 1

    def send_mission_start(self):
        """发送 mission 启动信号，避免节点处于 mission 未选中状态导致全 0 结果。"""
        try:
            self.mission_pub.publish(Int16(data=self.mission_value))
            rospy.sleep(0.1)
            self.mission_pub.publish(Int16(data=self.mission_value))
        except Exception:
            pass

    def _cb_rosout(self, msg: Log):
        text = msg.msg
        m_pool = POOL_RE.search(text)
        if m_pool:
            pool = m_pool.group(1)
            vals = {
                "enqueued": int(m_pool.group(2)),
                "rejected": int(m_pool.group(3)),
                "dropped": int(m_pool.group(4)),
                "block_timeout": int(m_pool.group(5)),
                "peak_depth": int(m_pool.group(6)),
            }
            with self.state.lock:
                self.state.latest_pool[pool] = vals
                for k, v in vals.items():
                    self.state.max_pool[pool][k] = max(self.state.max_pool[pool][k], v)
            return

        m_t = TIMING_RE.search(text)
        if m_t:
            stage = m_t.group(1)
            qwait = float(m_t.group(2))
            exec_ms = float(m_t.group(3))
            e2e_ms = float(m_t.group(4)) if m_t.group(4) else 0.0
            n = int(m_t.group(5))
            if n <= 0:
                return
            with self.state.lock:
                self.state.latest_timing[stage] = {
                    "queue_wait": qwait,
                    "exec": exec_ms,
                    "e2e": e2e_ms,
                    "n": n,
                }
                self.state.timing_weighted_sum[stage]["queue_wait"] += qwait * n
                self.state.timing_weighted_sum[stage]["exec"] += exec_ms * n
                self.state.timing_weighted_sum[stage]["e2e"] += e2e_ms * n
                self.state.timing_weighted_sum[stage]["n"] += n

    def _find_dlio_proc(self):
        if not HAS_PSUTIL:
            return None
        for p in psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                name = p.info.get("name") or ""
                cmd = " ".join(p.info.get("cmdline") or [])
                if "dlio_odom_node" in name or "dlio_odom_node" in cmd:
                    return p
            except Exception:
                continue
        return None

    def _cpu_mem(self):
        if not HAS_PSUTIL:
            return -1.0, -1.0

        if self.dlio_proc is None or not self.dlio_proc.is_running():
            self.dlio_proc = self._find_dlio_proc()
            if self.dlio_proc is None:
                return -1.0, -1.0
            try:
                self.dlio_proc.cpu_percent(interval=None)
            except Exception:
                pass

        try:
            cpu = self.dlio_proc.cpu_percent(interval=None)
            mem = self.dlio_proc.memory_info().rss / (1024.0 * 1024.0)
            return cpu, mem
        except Exception:
            self.dlio_proc = None
            return -1.0, -1.0

    def _rates_tick(self, interval_s=1.0):
        with self.state.lock:
            c = dict(self.state.counts)
            self.state.counts = {"odom": 0, "deskewed": 0, "path": 0}
        return {k: v / interval_s for k, v in c.items()}

    def _snapshot(self, run_name, rate):
        rates = self._rates_tick(1.0)
        cpu, mem = self._cpu_mem()
        with self.state.lock:
            latest_pool = json.loads(json.dumps(self.state.latest_pool))
            latest_timing = json.loads(json.dumps(self.state.latest_timing))
        return {
            "ts": datetime.now().isoformat(timespec="seconds"),
            "run": run_name,
            "bag_rate": rate,
            "odom_hz": rates["odom"],
            "deskewed_hz": rates["deskewed"],
            "path_hz": rates["path"],
            "cpu_percent": cpu,
            "mem_mb": mem,
            "latest_pool": latest_pool,
            "latest_timing": latest_timing,
        }

    @staticmethod
    def _stats(arr):
        if not arr:
            return {"mean": 0.0, "min": 0.0, "max": 0.0, "std": 0.0}
        n = len(arr)
        mean = sum(arr) / n
        var = sum((x - mean) ** 2 for x in arr) / n
        return {"mean": mean, "min": min(arr), "max": max(arr), "std": math.sqrt(var)}

    def _render(self, run_name, rate, elapsed_s, snap):
        os.system("clear")
        print("=" * 88)
        print(f"DLIO BAG Benchmark | run={run_name} | bag_rate={rate}x | elapsed={elapsed_s:.0f}s")
        print("=" * 88)
        print(f"CPU(dlio): {snap['cpu_percent']:.2f}%   MEM(dlio): {snap['mem_mb']:.1f} MB")
        print(
            f"Topic Hz  | odom={snap['odom_hz']:.2f}  deskewed={snap['deskewed_hz']:.2f}  path={snap['path_hz']:.2f}"
        )

        pp = snap["latest_pool"]["PublishPool"]
        op = snap["latest_pool"]["ObsPool"]
        sp = snap["latest_pool"]["SubmapPool"]
        print("-" * 88)
        print(f"PublishPool | drop={pp['dropped']} reject={pp['rejected']} block_to={pp['block_timeout']} peak={pp['peak_depth']}")
        print(f"ObsPool     | drop={op['dropped']} reject={op['rejected']} block_to={op['block_timeout']} peak={op['peak_depth']}")
        print(f"SubmapPool  | drop={sp['dropped']} reject={sp['rejected']} block_to={sp['block_timeout']} peak={sp['peak_depth']}")

        tp = snap["latest_timing"]["publish"]
        to = snap["latest_timing"]["observe"]
        ts = snap["latest_timing"]["submap"]
        print("-" * 88)
        print(f"Timing publish | qwait={tp['queue_wait']:.3f}ms exec={tp['exec']:.3f}ms e2e={tp['e2e']:.3f}ms n={tp['n']}")
        print(f"Timing observe | qwait={to['queue_wait']:.3f}ms exec={to['exec']:.3f}ms n={to['n']}")
        print(f"Timing submap  | qwait={ts['queue_wait']:.3f}ms exec={ts['exec']:.3f}ms e2e={ts['e2e']:.3f}ms n={ts['n']}")
        print("=" * 88)

    def run_one(self, bag_path, rate, run_name):
        self.state.reset_for_new_run()
        self.dlio_proc = self._find_dlio_proc() if HAS_PSUTIL else None
        if self.dlio_proc is not None:
            try:
                self.dlio_proc.cpu_percent(interval=None)
            except Exception:
                pass

        # 在每轮回放前先发送 mission，避免 dlio 因 mission gate 直接 return
        self.send_mission_start()

        cmd = ["rosbag", "play", "--clock", "--rate", str(rate), bag_path]
        proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.proc_ref = proc

        rows = []
        t0 = time.time()
        startup_timeout_s = float(rospy.get_param("~startup_timeout_s", 12.0))
        startup_ok = False
        startup_fail_reason = ""

        while proc.poll() is None and not rospy.is_shutdown():
            time.sleep(1.0)
            snap = self._snapshot(run_name, rate)
            rows.append(snap)
            self._render(run_name, rate, time.time() - t0, snap)

            # 启动自检：若超过阈值仍无任何输出，标记失败并提前结束
            if not startup_ok:
                with self.state.lock:
                    total = dict(self.state.total_counts)
                if total["odom"] > 0 or total["deskewed"] > 0 or total["path"] > 0:
                    startup_ok = True
                elif (time.time() - t0) >= startup_timeout_s:
                    startup_fail_reason = (
                        f"startup timeout ({startup_timeout_s:.1f}s): no output on "
                        f"/dlio/odom_node/odom, /dlio/odom_node/pointcloud/deskewed, /dlio/odom_node/path"
                    )
                    proc.terminate()
                    break

        # final tick
        time.sleep(0.2)
        rows.append(self._snapshot(run_name, rate))

        # build summary
        odom = [r["odom_hz"] for r in rows]
        desk = [r["deskewed_hz"] for r in rows]
        path = [r["path_hz"] for r in rows]

        with self.state.lock:
            max_pool = json.loads(json.dumps(self.state.max_pool))
            tw = json.loads(json.dumps(self.state.timing_weighted_sum))

        timing_summary = {}
        for stage in ["publish", "observe", "submap"]:
            n = tw[stage]["n"]
            if n > 0:
                timing_summary[stage] = {
                    "avg_queue_wait_ms": tw[stage]["queue_wait"] / n,
                    "avg_exec_ms": tw[stage]["exec"] / n,
                    "avg_e2e_ms": tw[stage]["e2e"] / n if stage != "observe" else 0.0,
                    "samples": n,
                }
            else:
                timing_summary[stage] = {
                    "avg_queue_wait_ms": 0.0,
                    "avg_exec_ms": 0.0,
                    "avg_e2e_ms": 0.0,
                    "samples": 0,
                }

        summary = {
            "run": run_name,
            "bag_rate": rate,
            "topic_hz": {
                "odom": self._stats(odom),
                "deskewed": self._stats(desk),
                "path": self._stats(path),
            },
            "pool_max": max_pool,
            "timing": timing_summary,
            "samples": len(rows),
            "exit_code": proc.returncode,
            "valid": True,
            "failure_reason": "",
        }

        with self.state.lock:
            total = dict(self.state.total_counts)

        if (not startup_ok) or (total["odom"] == 0 and total["deskewed"] == 0 and total["path"] == 0):
            summary["valid"] = False
            summary["failure_reason"] = startup_fail_reason or "no output observed during run"

        return rows, summary


def prompt_user():
    print("\n请选择回放模式:")
    print("  1 - 仅 1x")
    print("  2 - 仅 2x")
    print("  3 - 依次 1x -> 2x")
    print("  4 - 自定义速率")
    mode = input("请输入数字 (1/2/3/4): ").strip()

    if mode == "1":
        rates = [1.0]
    elif mode == "2":
        rates = [2.0]
    elif mode == "3":
        rates = [1.0, 2.0]
    elif mode == "4":
        val = float(input("请输入自定义速率(如 1.5): ").strip())
        rates = [val]
    else:
        print("输入无效，默认 1x")
        rates = [1.0]

    bag_path = input("请输入 bag 路径: ").strip()
    return bag_path, rates


def compare_1x_2x(summaries):
    if "1.0x" not in summaries or "2.0x" not in summaries:
        return {}
    s1 = summaries["1.0x"]
    s2 = summaries["2.0x"]

    def ratio(a, b):
        return (b / a) if a > 1e-9 else 0.0

    return {
        "odom_hz_ratio_2x_over_1x": ratio(s1["topic_hz"]["odom"]["mean"], s2["topic_hz"]["odom"]["mean"]),
        "deskewed_hz_ratio_2x_over_1x": ratio(s1["topic_hz"]["deskewed"]["mean"], s2["topic_hz"]["deskewed"]["mean"]),
        "path_hz_ratio_2x_over_1x": ratio(s1["topic_hz"]["path"]["mean"], s2["topic_hz"]["path"]["mean"]),
        "publish_e2e_ratio_2x_over_1x": ratio(
            s1["timing"]["publish"]["avg_e2e_ms"],
            s2["timing"]["publish"]["avg_e2e_ms"],
        ),
    }


def main():
    rospy.init_node("dlio_bag_benchmark", anonymous=True)

    try:
        nodes = rosnode.get_node_names()
        if "/dlio_odom_node" not in nodes:
            rospy.logerr("未检测到 /dlio_odom_node，请先手动启动 roslaunch dlio.launch")
            return
    except Exception:
        rospy.logerr("无法检查 ROS 节点列表，请确认主程序已启动")
        return

    bag_path, rates = prompt_user()
    if not os.path.exists(bag_path):
        print(f"bag 文件不存在: {bag_path}")
        return

    bench = BagBench()

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.expanduser(f"~/dlio_ws/benchmark_results/{ts}")
    os.makedirs(out_dir, exist_ok=True)

    all_rows = []
    summaries = {}

    for idx, rate in enumerate(rates, 1):
        run_name = f"run{idx}_{rate:.1f}x"
        print(f"\n准备开始 {run_name}，按回车继续...")
        input()

        rows, summary = bench.run_one(bag_path, rate, run_name)
        all_rows.extend(rows)
        summaries[f"{rate:.1f}x"] = summary

    # CSV time series
    csv_path = os.path.join(out_dir, "timeline.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "ts", "run", "bag_rate", "odom_hz", "deskewed_hz", "path_hz", "cpu_percent", "mem_mb",
            "pp_drop", "pp_reject", "pp_block_timeout", "pp_peak",
            "op_drop", "op_reject", "op_block_timeout", "op_peak",
            "sp_drop", "sp_reject", "sp_block_timeout", "sp_peak",
            "t_pub_qwait", "t_pub_exec", "t_pub_e2e",
            "t_obs_qwait", "t_obs_exec",
            "t_sub_qwait", "t_sub_exec", "t_sub_e2e",
        ])
        for r in all_rows:
            pp = r["latest_pool"]["PublishPool"]
            op = r["latest_pool"]["ObsPool"]
            sp = r["latest_pool"]["SubmapPool"]
            tp = r["latest_timing"]["publish"]
            to = r["latest_timing"]["observe"]
            tsu = r["latest_timing"]["submap"]
            w.writerow([
                r["ts"], r["run"], r["bag_rate"],
                f"{r['odom_hz']:.3f}", f"{r['deskewed_hz']:.3f}", f"{r['path_hz']:.3f}",
                f"{r['cpu_percent']:.3f}", f"{r['mem_mb']:.3f}",
                pp["dropped"], pp["rejected"], pp["block_timeout"], pp["peak_depth"],
                op["dropped"], op["rejected"], op["block_timeout"], op["peak_depth"],
                sp["dropped"], sp["rejected"], sp["block_timeout"], sp["peak_depth"],
                f"{tp['queue_wait']:.3f}", f"{tp['exec']:.3f}", f"{tp['e2e']:.3f}",
                f"{to['queue_wait']:.3f}", f"{to['exec']:.3f}",
                f"{tsu['queue_wait']:.3f}", f"{tsu['exec']:.3f}", f"{tsu['e2e']:.3f}",
            ])

    # JSON summary
    result = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "bag": bag_path,
        "runs": summaries,
        "comparison_1x_2x": compare_1x_2x(summaries),
    }
    json_path = os.path.join(out_dir, "summary.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    print("\n测试完成")
    print(f"CSV:  {csv_path}")
    print(f"JSON: {json_path}")


if __name__ == "__main__":
    main()
