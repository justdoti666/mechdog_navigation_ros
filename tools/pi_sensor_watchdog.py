#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通用传感器看门狗 (pi_sensor_watchdog.py)

设计目标: 现在只有深度相机, 以后会有激光雷达 / 前向超声 ×3 / 底部超声。
          ⇒ 配置驱动: 加一行 CONFIG 就能一起看, 不用改逻辑。

工作方式:
  --oneshot  : 采样一轮(默认 3 秒), 判断是否健康, 坏则累计 strike; 适合 crontab 每分钟跑
  --loop     : 常驻, 每 INTERVAL 秒跑一轮
  --selftest : 只打印本轮采样结果(不累计、不恢复), 用来确认判据是否合理

判据(kind):
  depth  : 帧率 >= min_rate, 且"有效像素占比" >= min_valid (全 0 帧 = 相机死了, 只看帧率会漏)
  any    : 只查帧率

恢复动作(action):
  cam    : 重启 Astra 相机 (bash /home/chj/pi_cam_fix.sh)
  none   : 只告警

凭据/环境: 需要 ROS_DOMAIN_ID=42 + 已 source ROS 与工作区(由调用方保证, 见 pi_watchdog_run.sh)
"""
import argparse
import os
import subprocess
import sys
import time
from datetime import datetime

# ── 配置: 加传感器只动这里 ───────────────────────────────────────────────
CONFIG = [
    dict(name="Astra 深度", topic="/camera/depth/image_raw", kind="depth",
         min_rate=5.0, min_valid=0.05, strikes=2, action="cam",
         note="全 0 帧=相机抽风/挂掉, 需重启相机"),
    # 以下为将来预留(装上后再启用, 现在留注释不参与判断):
    # dict(name="RPLIDAR A1M8", topic="/scan", kind="any", min_rate=3.0,
    #      strikes=2, action="lidar", note="0.15~12m 水平扫描"),
    # dict(name="前向超声×3", topic="/ultrasonic", kind="any", min_rate=5.0,
    #      strikes=2, action="ultrasonic", note="无回波=4m 内无表面"),
]
SAMPLE_SEC = 5.0
WARMUP_SEC = 5.0           # 等 DDS 发现 + 首帧(实测 0.14~2.8 s 波动), 不计入帧率
SKIP_AFTER_BOOT_SEC = 300.0  # 开机 5 min 内跳过本轮: 相机刚起 + 系统负载高, 实测会误报 3.2 Hz
INTERVAL = 20.0            # --loop 模式间隔
COOLDOWN_SEC = 180.0       # 恢复动作冷却, 防反复重启
STATE = "/home/chj/.watchdog_strikes.json"
LOG = "/home/chj/watchdog.log"


def log(msg):
    line = "%s %s" % (datetime.now().strftime("%F %T"), msg)
    print(line, flush=True)
    try:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass


def sample(cfg):
    """采样 SAMPLE_SEC 秒, 返回 (帧数, 有效帧数, 平均有效率)"""
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    got = {"n": 0, "ok": 0, "val": []}

    class S(Node):
        def __init__(self):
            super().__init__("sensor_watchdog")
            self.create_subscription(Image, cfg["topic"], self.cb, qos_profile_sensor_data)

        def cb(self, m):
            got["n"] += 1
            if cfg.get("kind") != "depth":
                got["val"].append(1.0)
                return
            try:
                a = np.frombuffer(m.data, dtype=np.uint16)
                if a.size == 0:
                    got["val"].append(0.0)
                    return
                a = a[::311]                    # 抽样判断, 不做全量统计(省 CPU)
                v = float(np.count_nonzero(a)) / float(a.size)
                got["val"].append(v)
                if v >= cfg.get("min_valid", 0.05):
                    got["ok"] += 1
            except Exception:
                got["val"].append(0.0)

    rclpy.init()
    n = S()
    t0 = time.time()
    while time.time() - t0 < WARMUP_SEC and got["n"] == 0:
        rclpy.spin_once(n, timeout_sec=0.2)
    got["n"] = 0
    got["ok"] = 0
    got["val"] = []
    t1 = time.time()
    while time.time() - t1 < SAMPLE_SEC:
        rclpy.spin_once(n, timeout_sec=0.2)
    rate = got["n"] / SAMPLE_SEC
    avg = sum(got["val"]) / len(got["val"]) if got["val"] else 0.0
    n.destroy_node()
    rclpy.shutdown()
    return rate, got["ok"], avg


def env_snapshot():
    def run(cmd):
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout
            return out.strip()
        except Exception:
            return ""
    throttled = run(["vcgencmd", "get_throttled"]).replace("throttled=", "") or "-"
    usb = run(["lsusb"])
    usb_astra = str(sum(1 for ln in usb.splitlines() if "2bc5" in ln))
    cam = run(["pgrep", "-f", "[a]stra_camera_node"]).splitlines()
    return "throttled=%s usb_astra=%s cam_pid=%s" % (
        throttled, usb_astra, cam[0] if cam else "none")


def load_state():
    import json
    try:
        return json.load(open(STATE, encoding="utf-8"))
    except Exception:
        return {}


def save_state(st):
    import json
    try:
        json.dump(st, open(STATE, "w", encoding="utf-8"))
    except OSError:
        pass


def recover(cfg):
    act = cfg.get("action", "none")
    if act == "cam":
        log("恢复动作: 重启相机 (pi_cam_fix.sh)")
        subprocess.run(["bash", "/home/chj/pi_cam_fix.sh"], timeout=120,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        log("恢复动作: %s (未实现, 仅告警)" % act)


def one_round(apply_fix=True):
    try:
        uptime = float(open("/proc/uptime").read().split()[0])
    except Exception:
        uptime = 1e9
    if uptime < SKIP_AFTER_BOOT_SEC:
        log("开机 %.0f s (<%.0f s), 本轮跳过" % (uptime, SKIP_AFTER_BOOT_SEC))
        return True
    log("环境: " + env_snapshot())
    st = load_state()
    bad_any = False
    for cfg in CONFIG:
        try:
            rate, ok, avg = sample(cfg)
        except Exception as e:                      # 采样失败 = **工具故障**, 不是传感器故障
            log("[%s] 采样异常: %s ⇒ 视为工具故障: 本轮不判定、不触发恢复(避免误杀健康设备)"
                % (cfg["name"], e))
            continue
        healthy = (rate >= cfg["min_rate"]) and (avg >= cfg.get("min_valid", 0.0))
        log("[%s] rate=%.1fHz (需>=%.1f) | 有效帧=%d/%d | 平均有效率=%.1f%% ⇒ %s"
            % (cfg["name"], rate, cfg["min_rate"], ok, int(rate * SAMPLE_SEC),
               avg * 100.0, "健康" if healthy else "异常"))
        key = cfg["topic"]
        if healthy:
            st[key] = {"strikes": 0, "last_fix": st.get(key, {}).get("last_fix", 0.0)}
            continue
        bad_any = True
        s = int(st.get(key, {}).get("strikes", 0)) + 1
        last = float(st.get(key, {}).get("last_fix", 0.0))
        log("[%s] 连续异常 %d/%d 轮" % (cfg["name"], s, cfg["strikes"]))
        if s >= cfg["strikes"] and apply_fix and (time.time() - last) > COOLDOWN_SEC:
            recover(cfg)
            s, last = 0, time.time()
        st[key] = {"strikes": s, "last_fix": last}
    save_state(st)
    return not bad_any


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true", help="只打印采样结果")
    ap.add_argument("--loop", action="store_true", help="常驻循环")
    ap.add_argument("--no-fix", action="store_true", help="只告警不恢复")
    a = ap.parse_args()
    if a.selftest:
        for cfg in CONFIG:
            rate, ok, avg = sample(cfg)
            print("[%s] %s ⇒ rate=%.1fHz 平均有效率=%.1f%%"
                  % (cfg["name"], cfg["topic"], rate, avg * 100.0))
        return 0
    if a.loop:
        log("看门狗启动(常驻): 间隔 %.0fs, 采样 %.0fs, 冷却 %.0fs" % (INTERVAL, SAMPLE_SEC, COOLDOWN_SEC))
        while True:
            one_round(apply_fix=not a.no_fix)
            time.sleep(INTERVAL)
    ok = one_round(apply_fix=not a.no_fix)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
