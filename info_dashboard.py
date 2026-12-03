#!/usr/bin/env python3
"""btop-style terminal dashboard for the Go2 SLAM + Nav2 stack.

Run:
    python3 info_dashboard.py
    python3 info_dashboard.py --demo
    python3 info_dashboard.py --demo --frames 2   # render two frames and exit

Keys:
    q        quit
    Tab      next filter (Shift-Tab previous)
    1..8     All / Errors / Warnings / Sim / SLAM / Nav2 / Actions / TF
    e/w/a    jump to Errors / Warnings / All
    /        search current filter
    p        pause the visible log stream
    f        toggle follow (auto-scroll)
    ↑/↓ j/k  scroll
    PgUp/PgDn
    Home/End top / follow tail
    c        clear log buffer
    r        refresh status now
    s        save a diagnostic snapshot in the background
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Deque, Dict, List, Optional, Tuple

import curses

ROOT = Path(__file__).resolve().parent
ROS_ENV = (
    "source /opt/ros/humble/setup.bash; "
    "source /opt/go2_ros2_ws/install/setup.bash; "
)

NOISE_RE = re.compile(
    r"TF_OLD_DATA|Possible reasons are listed|buffer_core\.cpp|"
    r"A few render frames may be required|Annotator .* returned None|"
    r"texture streaming|material:binding not found|"
    r"DLSS increasing input dimensions|"
    r"IsaacCreateRTXLidarScanBuffer is deprecated|"
    r"frameSkipCount input is deprecated|Forcing fy to fx|"
    r"Reading from targetPrim is deprecated|"
    r"Deprecated: direct use of ITimeline|GLFW initialization failed|"
    r"Failed to startup plugin carb.windowing|"
    r"Requesting texture to use texture streaming|"
    r"OmniHub|Hub encountered error|Hub failed to launch|carb.omniclient|"
    r"Authorization required, but no authorization protocol specified",
    re.IGNORECASE,
)
ERR_RE = re.compile(r"\[ERROR\]|\bERROR\b|\bFATAL\b|Failed|failed|abort|died|exception", re.IGNORECASE)
WARN_RE = re.compile(r"\[WARN\]|\bWARN\b|Warning", re.IGNORECASE)
SERVICE_RE = re.compile(r"^go2_x5_(?:isaac_sim|ros2_backend)\s+\|\s*")
TS_RE = re.compile(r"^(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})(?:\.\d+)?Z?\s+(.*)$")

FILTERS = ["All", "Errors", "Warnings", "Sim", "SLAM", "Nav2", "Actions", "TF"]
TOPIC_PRIORITY = {
    "/livox/lidar": 0, "/livox/imu": 1, "/Odometry": 2,
    "/cloud_registered": 3, "/map": 4, "/nav_scan": 5,
    "/cmd_vel": 6, "/tf": 7, "/scan": 8, "/joint_states": 9,
}

FILTER_COMP = {
    "Sim": "sim",
    "SLAM": "slam",
    "Nav2": "nav2",
    "Actions": "actions",
    "TF": "tf",
}
COMP_COLOR = {
    "sim": "SIM",
    "slam": "SLAM",
    "nav2": "NAV2",
    "actions": "ACTION",
    "tf": "TF",
    "other": "INFO",
}
COLOR_ID = {
    "ERROR": 1,
    "WARN": 2,
    "OK": 3,
    "SIM": 4,
    "SLAM": 5,
    "NAV2": 6,
    "ACTION": 7,
    "TF": 8,
    "INFO": 0,
    "DIM": 9,
    "TITLE": 10,
}
COMPONENT_KEYS = (
    "laser_mapping|dog_slam_mapper|fast_lio|FAST-LIO|slam|Odometry|cloud_registered",
    "planner_server|controller_server|bt_navigator|behavior_server|waypoint_follower|"
    "velocity_smoother|global_costmap|local_costmap|navigate_to_pose|Goal",
    "follow_line|pass_l_corner|dog_autonomy_actions",
)


def classify(line: str) -> Tuple[str, str]:
    low = line.lower()
    if "go2_x5_isaac_sim" in low or "isaac" in low:
        comp = "sim"
    elif re.search(COMPONENT_KEYS[0], line, re.IGNORECASE):
        comp = "slam"
    elif re.search(COMPONENT_KEYS[1], line, re.IGNORECASE):
        comp = "nav2"
    elif re.search(COMPONENT_KEYS[2], line, re.IGNORECASE):
        comp = "actions"
    elif re.search(r"TF_|transform|odom|map->", line, re.IGNORECASE):
        comp = "tf"
    else:
        comp = "other"

    if ERR_RE.search(line):
        level = "ERROR"
    elif WARN_RE.search(line):
        level = "WARN"
    else:
        level = "INFO"
    return comp, level


def clean_line(line: str) -> str:
    line = SERVICE_RE.sub("", line)
    match = TS_RE.match(line)
    if match:
        line = f"{match.group(1)[11:]} {match.group(2)}"
    line = line.replace("\t", "    ").replace("\r", "")
    return "".join(ch if ch.isprintable() else " " for ch in line).rstrip()


def rate_bar(rate: Optional[float], max_rate: float = 3.0, width: int = 5) -> str:
    if rate is None:
        return "[" + "-" * width + "]"
    filled = min(width, max(0, int(round(rate / max_rate * width))))
    return "[" + "#" * filled + "-" * (width - filled) + "]"


def fmt_rate(rate: Optional[float]) -> str:
    return "-- Hz" if rate is None else f"{rate:4.1f}Hz"


class LogCollector:
    def __init__(self, dashboard: "Dashboard") -> None:
        self.dashboard = dashboard
        self.stop_event = threading.Event()
        self.proc: Optional[subprocess.Popen] = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def _containers_running(self) -> bool:
        try:
            result = subprocess.run(
                ["docker", "compose", "ps", "-q"],
                cwd=ROOT,
                capture_output=True,
                text=True,
                timeout=4,
            )
            return bool(result.stdout.strip())
        except Exception:
            return False

    def _run(self) -> None:
        while not self.stop_event.is_set():
            if not self._containers_running():
                self.dashboard.set_message("waiting for containers (start with ./start.sh)", 4)
                self.stop_event.wait(3.0)
                continue

            cmd = [
                "docker", "compose", "logs", "-f", "--no-color",
                "--timestamps", "--tail=200",
            ]
            try:
                self.proc = subprocess.Popen(
                    cmd,
                    cwd=ROOT,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    encoding="utf-8",
                    errors="replace",
                    bufsize=1,
                )
            except Exception as exc:
                self.dashboard.set_message(f"log stream failed: {exc}", 5)
                self.stop_event.wait(3.0)
                continue

            assert self.proc.stdout is not None
            for line in self.proc.stdout:
                if self.stop_event.is_set():
                    break
                self.dashboard.add_line(line.rstrip("\n"))

            try:
                self.proc.terminate()
                self.proc.wait(timeout=2)
            except Exception:
                pass
            self.dashboard.set_message("log stream ended; retrying", 3)
            self.stop_event.wait(2.0)

    def stop(self) -> None:
        self.stop_event.set()
        if self.proc is not None:
            try:
                self.proc.terminate()
            except Exception:
                pass


class TopicWatcher:
    """Run `ros2 topic echo` for one selected topic and feed the TUI."""

    def __init__(self, dashboard: "Dashboard") -> None:
        self.dashboard = dashboard
        self.stop_event = threading.Event()
        self.proc: Optional[subprocess.Popen] = None
        self.thread: Optional[threading.Thread] = None
        self.topic = ""

    def start(self, topic: str) -> None:
        self.stop()
        self.topic = topic
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self) -> None:
        if not self.dashboard.containers_running():
            self.dashboard.add_topic_line("[topic echo] containers are not running")
            return

        command = (
            f"stdbuf -oL ros2 topic echo {shlex.quote(self.topic)} "
            "--no-arr --truncate-length 80 --qos-reliability best_effort"
        )
        try:
            self.proc = subprocess.Popen(
                ["docker", "compose", "exec", "-T", "ros2-backend", "bash", "-lc",
                 ROS_ENV + command],
                cwd=ROOT,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
            )
        except Exception as exc:
            self.dashboard.add_topic_line(f"[topic echo] failed: {exc}")
            return

        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            if self.stop_event.is_set():
                break
            self.dashboard.add_topic_line(line.rstrip("\n"))
        try:
            self.proc.terminate()
            self.proc.wait(timeout=1)
        except Exception:
            pass
        if not self.stop_event.is_set():
            self.dashboard.add_topic_line("[topic echo ended]")

    def stop(self) -> None:
        self.stop_event.set()
        if self.proc is not None:
            try:
                self.proc.terminate()
            except Exception:
                pass
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self.proc = None
        self.thread = None


class Dashboard:
    def __init__(self, demo: bool = False, frames: int = 0, state_dump: str = "") -> None:
        self.demo = demo
        self.frames = frames
        self.state_dump = state_dump
        self.frame_count = 0
        self.lock = threading.RLock()
        self.lines: Deque[Tuple[str, str, str]] = deque(maxlen=12000)
        self.counts: Dict[str, int] = {name: 0 for name in FILTERS}
        self.status: Dict[str, object] = {}
        self.filter_index = 0
        self.follow = True
        self.paused = False
        self.paused_snapshot: Optional[List[Tuple[str, str, str]]] = None
        self.scroll = 0
        self.search = ""
        self.message = ""
        self.message_expire = 0.0
        self.snapshot_running = False
        self.side_win: Optional[curses.window] = None
        self.topics_win: Optional[curses.window] = None
        self.log_win: Optional[curses.window] = None
        self.last_size: Optional[Tuple[int, int]] = None
        self.focus = "log"
        self.mode = "home"          # home | topics | log
        self.last_mode = ""
        self.topic_connected: Optional[bool] = None
        self.layout_topics_bottom = 0
        self.topic_list: List[Tuple[str, str]] = []
        self.topic_index = 0
        self.topic_offset = 0
        self.topic_rates: Dict[str, float] = {}
        self.topic_detail = ""
        self.topic_lines: Deque[str] = deque(maxlen=6000)
        self.watched_topic = ""
        self.topic_watcher: Optional[TopicWatcher] = None
        self.topic_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self.status_event = threading.Event()
        self.full_running = False
        self.last_full = time.monotonic() - 25.0
        self.collector: Optional[LogCollector] = None
        self.status_thread: Optional[threading.Thread] = None
        self.colors = False

        if demo:
            self._populate_demo()

    # ----------------------------- data -----------------------------

    def _populate_demo(self) -> None:
        samples = [
            ("go2_x5_isaac_sim | 2026-12-02T17:55:01.100Z [offline_twin] Ready: scene=offline_twin_eaicon_arena", "sim", "INFO"),
            ("go2_x5_isaac_sim | 2026-12-02T17:55:01.200Z [offline_twin] lidar_mid360=true imu_200hz=true", "sim", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:02.100Z [laser_mapping] IMU and lidar initialized", "slam", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:02.200Z [dog_slam_mapper] map 276x285 @ 0.05m", "slam", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:03.100Z [planner_server] Activating", "nav2", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:03.200Z [controller_server] Controller Server has FollowPath controllers available.", "nav2", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:03.300Z [bt_navigator] Begin navigating from (0.00, 0.00) to (1.20, 0.00)", "nav2", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:04.100Z [controller_server] Goal reached; SUCCEEDED", "nav2", "OK"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:04.200Z [dog_slam_mapper] Warning: TF_OLD_DATA ignored", "slam", "WARN"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:04.300Z [planner_server] Failed to create plan: goal in lethal space", "nav2", "ERROR"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:04.400Z [bt_navigator] Goal rejected by planner", "nav2", "ERROR"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:05.100Z [follow_line_action_server] line detected, lateral_error=0.02", "actions", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:05.200Z [pass_l_corner_action_server] corner clearance=0.41m", "actions", "INFO"),
            ("go2_x5_ros2_backend | 2026-12-02T17:55:05.300Z [tf2_echo] map->base_link OK", "tf", "INFO"),
        ]
        for line, comp, level in samples:
            with self.lock:
                self.lines.append((clean_line(line), comp, level))
                self._count(comp, level)
        self.topic_list = [
            ("/livox/lidar", "sensor_msgs/msg/PointCloud2"),
            ("/livox/imu", "sensor_msgs/msg/Imu"),
            ("/Odometry", "nav_msgs/msg/Odometry"),
            ("/cloud_registered", "sensor_msgs/msg/PointCloud2"),
            ("/map", "nav_msgs/msg/OccupancyGrid"),
            ("/nav_scan", "sensor_msgs/msg/LaserScan"),
            ("/cmd_vel", "geometry_msgs/msg/Twist"),
            ("/tf", "tf2_msgs/msg/TFMessage"),
        ]
        self.topic_rates = {
            "/livox/lidar": 2.5, "/livox/imu": 50.0, "/Odometry": 2.5,
            "/cloud_registered": 2.4, "/map": 2.4, "/nav_scan": 2.4,
            "/cmd_vel": 0.0,
        }
        self.topic_detail = "sensor_msgs/msg/PointCloud2  pub=1 sub=1  2.5Hz"
        self.topic_connected = True

        self.status = {
            "containers": {"go2_x5_isaac_sim": "running", "go2_x5_ros2_backend": "running"},
            "offline": False,
            "sim": {"step": 1827, "paused": False},
            "cpu": "12%",
            "mem": "1.1G",
            "rates": {"lidar": 2.5, "imu": 50.0, "odom": 2.5, "cloud": 2.4, "map": 2.4, "scan": 2.4, "cmd": 0.0, "joint": 20.0},
            "tf_map": True,
            "tf_odom": True,
            "nav2": (5, 5),
            "map": "276x285",
            "gcost": "276x285",
            "lcost": "60x60",
        }

    def _count(self, comp: str, level: str) -> None:
        self.counts["All"] = self.counts.get("All", 0) + 1
        if level == "ERROR":
            self.counts["Errors"] = self.counts.get("Errors", 0) + 1
        elif level == "WARN":
            self.counts["Warnings"] = self.counts.get("Warnings", 0) + 1
        key = {
            "sim": "Sim",
            "slam": "SLAM",
            "nav2": "Nav2",
            "actions": "Actions",
            "tf": "TF",
        }.get(comp)
        if key:
            self.counts[key] = self.counts.get(key, 0) + 1

    def add_line(self, raw_line: str) -> None:
        if NOISE_RE.search(raw_line):
            return
        text = clean_line(raw_line)
        if not text:
            return
        comp, level = classify(text)
        with self.lock:
            self.lines.append((text, comp, level))
            self._count(comp, level)

    def set_message(self, text: str, seconds: float = 4.0) -> None:
        with self.lock:
            self.message = text
            self.message_expire = time.monotonic() + seconds

    def get_message(self) -> str:
        with self.lock:
            if self.message and time.monotonic() <= self.message_expire:
                return self.message
            return ""

    def clear(self) -> None:
        with self.lock:
            self.lines.clear()
            self.counts = {name: 0 for name in FILTERS}
            self.paused_snapshot = None
            self.paused = False
            self.scroll = 0

    def toggle_pause(self) -> None:
        with self.lock:
            if self.paused:
                self.paused = False
                self.paused_snapshot = None
            else:
                self.paused = True
                self.follow = False
                self.paused_snapshot = list(self.lines)
        self.set_message("PAUSED" if self.paused else "resumed", 2)

    def filtered_lines(self) -> List[Tuple[str, str, str]]:
        with self.lock:
            source = self.paused_snapshot if (self.paused and self.paused_snapshot is not None) else list(self.lines)
            search = self.search
            name = FILTERS[self.filter_index]

        out: List[Tuple[str, str, str]] = []
        comp_wanted = FILTER_COMP.get(name)
        for text, comp, level in source:
            if name == "Errors" and level != "ERROR":
                continue
            if name == "Warnings" and level != "WARN":
                continue
            if comp_wanted is not None and comp != comp_wanted:
                continue
            if search and search.lower() not in text.lower():
                continue
            out.append((text, comp, level))
        return out

    def scroll_by(self, delta: int) -> None:
        total = len(self.filtered_lines())
        max_scroll = max(0, total - 1)
        self.follow = False
        self.scroll = max(0, min(max_scroll, self.scroll + delta))

    def page_by(self, delta: int) -> None:
        self.scroll_by(delta * 10)

    def jump_top(self) -> None:
        total = len(self.filtered_lines())
        self.follow = False
        self.scroll = max(0, total - 1)

    def jump_tail(self) -> None:
        self.follow = True
        self.scroll = 0
        self.paused = False
        self.paused_snapshot = None

    # ----------------------------- status -----------------------------

    @staticmethod
    def _run(cmd: List[str], timeout: float = 5.0) -> str:
        try:
            result = subprocess.run(
                cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout
            )
            return (result.stdout or "") + (result.stderr or "")
        except Exception:
            return ""

    def _ros(self, command: str, timeout: float = 5.0) -> str:
        return self._run(
            ["docker", "compose", "exec", "-T", "ros2-backend", "bash", "-lc", ROS_ENV + command],
            timeout=timeout,
        )

    def _containers(self) -> Dict[str, str]:
        out = self._run(
            ["docker", "compose", "ps", "--format", "{{.Name}}|{{.State}}"], timeout=4
        )
        result: Dict[str, str] = {}
        for line in out.splitlines():
            if "|" in line:
                name, state = line.split("|", 1)
                result[name.strip()] = state.strip()
        return result

    def _sim_health(self) -> Dict[str, object]:
        try:
            with urllib.request.urlopen("http://127.0.0.1:8766/health", timeout=2) as response:
                data = json.load(response)
            return {"step": data.get("step_count"), "paused": data.get("paused")}
        except Exception:
            return {}

    def _stats(self) -> Tuple[str, str]:
        out = self._run(
            ["docker", "stats", "--no-stream", "--format",
             "{{.Name}}|{{.CPUPerc}}|{{.MemUsage}}"],
            timeout=4,
        )
        cpu = "?"
        mem = "?"
        for line in out.splitlines():
            parts = line.split("|")
            if len(parts) >= 3 and parts[0] == "go2_x5_ros2_backend":
                cpu = parts[1].strip()
                mem = parts[2].split("/")[0].strip()
        return cpu, mem

    def _topic_rate(self, topic: str) -> Optional[float]:
        out = self._ros(f"timeout 2 ros2 topic hz {topic}", timeout=4)
        match = re.search(r"average rate:\s*([0-9.]+)", out)
        if not match:
            return None
        try:
            return float(match.group(1))
        except ValueError:
            return None

    def _map_dims(self, topic: str) -> str:
        out = self._ros(f"timeout 2 ros2 topic echo {topic} --once --field info", timeout=4)
        width = re.search(r"width:\s*(\d+)", out)
        height = re.search(r"height:\s*(\d+)", out)
        if width and height:
            return f"{width.group(1)}x{height.group(1)}"
        return "--"

    def _lifecycle(self) -> Tuple[int, int]:
        cmd = (
            "for n in planner_server controller_server bt_navigator behavior_server velocity_smoother; "
            "do printf '%s ' \"$n\"; timeout 1 ros2 lifecycle get \"/$n\"; done"
        )
        out = self._ros(cmd, timeout=7)
        total = 5
        active = len(re.findall(r"\bactive\b", out, re.IGNORECASE))
        return active, total

    def refresh_light(self) -> None:
        """Fast header refresh: containers, sim step, CPU/memory only."""
        containers = self._containers()
        running = {k: v for k, v in containers.items() if v.lower() == "running"}
        sim = self._sim_health() if running else {}
        cpu, mem = self._stats() if running else ("?", "?")
        with self.lock:
            status = dict(self.status)
            status["containers"] = containers
            status["offline"] = not bool(running)
            if running:
                status["sim"] = sim
                status["cpu"] = cpu
                status["mem"] = mem
            self.status = status

    def _full_probe(self) -> Dict[str, object]:
        """One docker exec, many short background probes.

        Keeping this to one exec avoids ten concurrent `docker compose exec`
        calls starving the live log stream.
        """
        script = r"""
probe_rate() {
  local name="$1" topic="$2" out rate
  out="$(timeout 5 ros2 topic hz "$topic" 2>&1 || true)"
  rate="$(printf '%s\n' "$out" | sed -n 's/.*average rate: \([0-9.]*\).*/\1/p' | head -1)"
  echo "RATE $name ${rate:-}"
}
probe_rate lidar /livox/lidar &
probe_rate imu /livox/imu &
probe_rate odom /Odometry &
probe_rate cloud /cloud_registered &
probe_rate map /map &
probe_rate scan /nav_scan &
probe_rate cmd /cmd_vel &
probe_rate joint /joint_states &

probe_tf() {
  local name="$1" parent="$2" child="$3" out
  out="$(timeout 3 ros2 run tf2_ros tf2_echo "$parent" "$child" 2>&1 || true)"
  if printf '%s\n' "$out" | grep -q "Translation:"; then
    echo "TF $name 1"
  else
    echo "TF $name 0"
  fi
}
probe_tf map map base_link &
probe_tf odom odom base_link &

probe_map() {
  local name="$1" topic="$2" out w h
  out="$(timeout 4 ros2 topic echo "$topic" --once --field info 2>&1 || true)"
  w="$(printf '%s\n' "$out" | awk '/width:/{print $2; exit}')"
  h="$(printf '%s\n' "$out" | awk '/height:/{print $2; exit}')"
  if [ -n "$w" ] && [ -n "$h" ]; then
    echo "MAP $name ${w}x${h}"
  else
    echo "MAP $name --"
  fi
}
probe_map map /map &
probe_map gcost /global_costmap/costmap &
probe_map lcost /local_costmap/costmap &

for n in planner_server controller_server bt_navigator behavior_server velocity_smoother; do
  st="$(timeout 2 ros2 lifecycle get "/$n" 2>&1 || true)"
  echo "NAV2 $n $st"
done
wait
"""
        out = self._ros(script, timeout=15)
        rates: Dict[str, Optional[float]] = {}
        tf_map = False
        tf_odom = False
        map_dims = "--"
        gcost_dims = "--"
        lcost_dims = "--"
        nav2_active = 0
        nav2_total = 5

        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0] == "RATE":
                key = parts[1]
                value = parts[2] if len(parts) >= 3 else ""
                try:
                    rates[key] = float(value)
                except ValueError:
                    rates[key] = None
            elif len(parts) >= 3 and parts[0] == "TF":
                if parts[1] == "map":
                    tf_map = parts[2] == "1"
                elif parts[1] == "odom":
                    tf_odom = parts[2] == "1"
            elif len(parts) >= 3 and parts[0] == "MAP":
                dims = parts[2]
                if parts[1] == "map":
                    map_dims = dims
                elif parts[1] == "gcost":
                    gcost_dims = dims
                elif parts[1] == "lcost":
                    lcost_dims = dims
            elif len(parts) >= 2 and parts[0] == "NAV2":
                if re.search(r"\bactive\b", line, re.IGNORECASE):
                    nav2_active += 1

        return {
            "rates": rates,
            "tf_map": tf_map,
            "tf_odom": tf_odom,
            "nav2": (nav2_active, nav2_total),
            "map": map_dims,
            "gcost": gcost_dims,
            "lcost": lcost_dims,
        }

    def refresh_full(self) -> None:
        containers = self._containers()
        running = {k: v for k, v in containers.items() if v.lower() == "running"}
        if not running:
            with self.lock:
                self.status = {"containers": containers, "offline": True}
            return

        sim = self._sim_health()
        cpu, mem = self._stats()
        probe = self._full_probe()

        with self.lock:
            self.status = {
                "containers": containers,
                "offline": False,
                "sim": sim,
                "cpu": cpu,
                "mem": mem,
                **probe,
            }

    def _full_worker(self) -> None:
        try:
            self.refresh_full()
        except Exception:
            pass
        finally:
            self.last_full = time.monotonic()
            self.full_running = False

    def status_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                self.refresh_light()
            except Exception:
                pass

            requested = self.status_event.is_set()
            self.status_event.clear()
            if (requested or time.monotonic() - self.last_full > 30.0) and not self.full_running:
                self.full_running = True
                threading.Thread(target=self._full_worker, daemon=True).start()

            self.status_event.wait(2.0)

    def take_snapshot(self) -> None:
        if self.snapshot_running:
            self.set_message("snapshot already running", 3)
            return
        self.snapshot_running = True
        self.set_message("snapshot running... (logs/reports)", 4)

        def worker() -> None:
            try:
                result = subprocess.run(
                    [str(ROOT / "info_manager.sh"), "snapshot"],
                    cwd=ROOT,
                    capture_output=True,
                    text=True,
                    timeout=180,
                )
                lines = (result.stdout or "").strip().splitlines()
                report = next((line.strip() for line in lines if "SUMMARY.txt" in line), "")
                self.set_message(f"snapshot done: {report}" if report else "snapshot done", 8)
            except Exception as exc:
                self.set_message(f"snapshot failed: {exc}", 8)
            finally:
                self.snapshot_running = False

        threading.Thread(target=worker, daemon=True).start()

    # ----------------------------- rendering -----------------------------

    def _init_colors(self) -> None:
        try:
            if not curses.has_colors():
                return
            curses.start_color()
            curses.use_default_colors()
            pairs = {
                1: (curses.COLOR_RED, -1),
                2: (curses.COLOR_YELLOW, -1),
                3: (curses.COLOR_GREEN, -1),
                4: (curses.COLOR_CYAN, -1),
                5: (curses.COLOR_GREEN, -1),
                6: (curses.COLOR_MAGENTA, -1),
                7: (curses.COLOR_YELLOW, -1),
                8: (curses.COLOR_BLUE, -1),
                9: (curses.COLOR_WHITE, -1),
                10: (curses.COLOR_CYAN, -1),
            }
            for pair_id, (fg, bg) in pairs.items():
                curses.init_pair(pair_id, fg, bg)
            self.colors = True
        except Exception:
            self.colors = False

    def _attr(self, key: str) -> int:
        if not self.colors:
            return curses.A_BOLD if key in ("ERROR", "WARN", "TITLE") else curses.A_NORMAL
        return curses.color_pair(COLOR_ID.get(key, 0))

    @staticmethod
    def _sanitize(text: str) -> str:
        return "".join(ch if ch.isprintable() else " " for ch in str(text))

    def _put(self, win: curses.window, row: int, col: int, text: str, width: int, attr: int = 0) -> None:
        text = self._sanitize(text)
        try:
            win.addnstr(row, col, text, max(0, width), attr)
        except curses.error:
            pass

    def _draw_header(self, stdscr: curses.window, width: int) -> None:
        status = self.status
        now = time.strftime("%H:%M:%S")
        containers = status.get("containers", {}) if isinstance(status, dict) else {}
        offline = status.get("offline", True) if isinstance(status, dict) else True
        sim = status.get("sim", {}) if isinstance(status, dict) else {}
        rates = status.get("rates", {}) if isinstance(status, dict) else {}
        nav2 = status.get("nav2", (0, 5)) if isinstance(status, dict) else (0, 5)
        tf_map = status.get("tf_map", False) if isinstance(status, dict) else False
        tf_odom = status.get("tf_odom", False) if isinstance(status, dict) else False
        map_dims = status.get("map", "--") if isinstance(status, dict) else "--"
        gcost = status.get("gcost", "--") if isinstance(status, dict) else "--"
        lcost = status.get("lcost", "--") if isinstance(status, dict) else "--"
        cpu = status.get("cpu", "?") if isinstance(status, dict) else "?"
        mem = status.get("mem", "?") if isinstance(status, dict) else "?"

        if offline:
            sim_text = "SIM OFFLINE"
        else:
            sim_text = f"SIM step={sim.get('step', '?')} {'PAUSED' if sim.get('paused') else 'RUN'}"

        line0 = (
            f" Go2 Dashboard  {now}  MODE {self.mode.upper()}  DOMAIN {status.get('domain', '42') if isinstance(status, dict) else '42'}"
            f"  {sim_text}"
            f"  CPU {cpu}  MEM {mem}"
            f"  ERR {self.counts.get('Errors', 0)}  WARN {self.counts.get('Warnings', 0)}"
        )
        self._put(stdscr, 0, 0, line0.ljust(width), width, curses.A_REVERSE | curses.A_BOLD)

        line1 = (
            f" LIDAR {rate_bar(rates.get('lidar'))} {fmt_rate(rates.get('lidar'))}"
            f"   ODOM {rate_bar(rates.get('odom'))} {fmt_rate(rates.get('odom'))}"
            f"   MAP {rate_bar(rates.get('map'))} {fmt_rate(rates.get('map'))}"
            f"   SCAN {rate_bar(rates.get('scan'))} {fmt_rate(rates.get('scan'))}"
        )
        self._put(stdscr, 1, 0, line1, width, self._attr("SIM"))

        line2 = (
            f" TF map->base {'OK' if tf_map else '--'}"
            f"  odom->base {'OK' if tf_odom else '--'}"
            f"  NAV2 {nav2[0]}/{nav2[1]}"
            f"  MAP {map_dims}  GC {gcost}  LC {lcost}"
        )
        if containers:
            short = []
            for name, state in containers.items():
                label = "sim" if "isaac" in name else "ros" if "ros2" in name else name
                short.append(f"{label}:{state}")
            line2 += "  " + " ".join(short)
        else:
            line2 += "  no containers"
        self._put(stdscr, 2, 0, line2, width, self._attr("TF"))

    def _draw_sidebar(self, win: curses.window, height: int, width: int) -> None:
        win.erase()
        win.box()
        win.addstr(0, 2, " FILTERS ", curses.A_REVERSE | curses.A_BOLD)
        for index, name in enumerate(FILTERS):
            row = index + 1
            if row >= height - 1:
                break
            count = self.counts.get(name, 0)
            prefix = ">" if index == self.filter_index else " "
            text = f"{prefix} {name:<8} {count:>6}"
            attr = curses.A_REVERSE if index == self.filter_index else self._attr(
                "ERROR" if name == "Errors" else
                "WARN" if name == "Warnings" else
                "SIM" if name == "Sim" else
                "SLAM" if name == "SLAM" else
                "NAV2" if name == "Nav2" else
                "ACTION" if name == "Actions" else
                "TF" if name == "TF" else "INFO"
            )
            self._put(win, row, 1, text, width - 2, attr)

        if height > len(FILTERS) + 2:
            row = len(FILTERS) + 2
            self._put(win, row, 1, " KEYS", width - 2, curses.A_BOLD)
            keys = [
                "q quit",
                "t topics",
                "l logs",
                "h home",
                "Enter watch",
                "S snapshot",
            ]
            for i, key in enumerate(keys):
                if row + 1 + i >= height - 1:
                    break
                self._put(win, row + 1 + i, 1, key, width - 2, self._attr("DIM"))

    def _selected_topic_unlocked(self) -> str:
        if 0 <= self.topic_index < len(self.topic_list):
            return self.topic_list[self.topic_index][0]
        return ""

    def selected_topic_name(self) -> str:
        with self.lock:
            return self._selected_topic_unlocked()

    def topic_type(self, name: str) -> str:
        with self.lock:
            for topic, topic_type in self.topic_list:
                if topic == name:
                    return topic_type
        return ""

    def containers_running(self) -> bool:
        return bool(self._run(["docker", "compose", "ps", "-q"], timeout=3).strip())

    def topic_rate_for(self, name: str) -> Optional[float]:
        with self.lock:
            if name in self.topic_rates:
                return self.topic_rates[name]
            status = dict(self.status)
        mapping = {
            "/livox/lidar": "lidar",
            "/livox/imu": "imu",
            "/Odometry": "odom",
            "/cloud_registered": "cloud",
            "/map": "map",
            "/nav_scan": "scan",
            "/cmd_vel": "cmd",
            "/joint_states": "joint",
        }
        key = mapping.get(name)
        rates = status.get("rates", {})
        if key and isinstance(rates, dict):
            value = rates.get(key)
            if isinstance(value, (int, float)):
                return float(value)
        return None

    def move_topic(self, delta: int) -> None:
        with self.lock:
            if not self.topic_list:
                return
            self.topic_index = max(0, min(len(self.topic_list) - 1, self.topic_index + delta))
            self.topic_detail = self.topic_list[self.topic_index][1]
        self.focus = "topics"

    def add_topic_line(self, text: str) -> None:
        if not text:
            return
        with self.lock:
            self.topic_lines.append(text)

    def refresh_topic_list(self) -> None:
        out = self._ros("ros2 topic list -t", timeout=5)
        topics = []
        for line in out.splitlines():
            match = re.match(r"^(\S+)\s+\[(.+)\]$", line.strip())
            if match:
                topics.append((match.group(1), match.group(2)))
        if not topics:
            with self.lock:
                self.topic_connected = False
            return
        topics.sort(key=lambda item: (TOPIC_PRIORITY.get(item[0], 1000), item[0]))
        with self.lock:
            self.topic_connected = True
            old = self._selected_topic_unlocked()
            self.topic_list = topics
            names = [item[0] for item in topics]
            if old in names:
                self.topic_index = names.index(old)
            else:
                self.topic_index = max(0, min(self.topic_index, len(topics) - 1))
            if self.topic_index < len(topics):
                new_name = topics[self.topic_index][0]
                if old != new_name or not self.topic_detail:
                    self.topic_detail = topics[self.topic_index][1]

    def refresh_topic_detail(self) -> None:
        name = self.selected_topic_name()
        if not name:
            return
        type_ = self.topic_type(name)
        info = self._ros(f"ros2 topic info {shlex.quote(name)} -v", timeout=5)
        pub = re.search(r"Publisher count:\s*(\d+)", info)
        sub = re.search(r"Subscription count:\s*(\d+)", info)
        rate_out = self._ros(f"timeout 3 ros2 topic hz {shlex.quote(name)}", timeout=5)
        match = re.search(r"average rate:\s*([0-9.]+)", rate_out)
        rate = float(match.group(1)) if match else None
        with self.lock:
            if rate is not None:
                self.topic_rates[name] = rate
            self.topic_detail = (
                f"{type_}  pub={pub.group(1) if pub else '?'} "
                f"sub={sub.group(1) if sub else '?'}  "
                f"{f'{rate:.1f}Hz' if rate is not None else 'rate=--'}"
            )

    def topics_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                self.refresh_topic_list()
            except Exception:
                pass
            self.stop_event.wait(10.0)

    def watch_selected_topic(self) -> None:
        name = self.selected_topic_name()
        if not name:
            self.set_message("no topic selected", 3)
            return
        if not self.containers_running():
            self.set_message("containers are not running", 3)
            return
        if self.topic_watcher is not None:
            self.topic_watcher.stop()
        with self.lock:
            self.watched_topic = name
            self.topic_lines.clear()
            self.topic_detail = self.topic_type(name)
        self.mode = "topics"
        self.focus = "topics"
        self.topic_watcher = TopicWatcher(self)
        self.topic_watcher.start(name)
        self.set_message(f"watching {name}; press l to return to logs", 4)
        threading.Thread(target=self.refresh_topic_detail, daemon=True).start()

    def stop_watching(self) -> None:
        if self.topic_watcher is not None:
            self.topic_watcher.stop()
            self.topic_watcher = None
        with self.lock:
            self.watched_topic = ""
        self.mode = "log"
        self.focus = "log"
        self.set_message("LOG MODE (h = home, t = topics)", 2)

    def _draw_topics(self, win: curses.window, height: int, width: int) -> None:
        win.erase()
        win.box()
        inner_w = max(1, width - 2)

        with self.lock:
            topics = list(self.topic_list)
            index = self.topic_index
            detail = self.topic_detail

        with self.lock:
            connected = self.topic_connected
        conn = "CONNECTED" if connected is True else "OFFLINE" if connected is False else "CONNECTING"
        count_text = f" {index + 1}/{len(topics)}" if topics else " 0/0"
        title = f" TOPICS{count_text} [{conn}]" + (" [focus]" if self.mode == "topics" else "")
        title_attr = self._attr("OK") if connected is True else (
            self._attr("ERROR") if connected is False else self._attr("WARN")
        )
        win.addstr(0, 2, title[:max(1, width - 4)], title_attr | curses.A_REVERSE | curses.A_BOLD)

        if not topics:
            self._put(win, 1, 1, "Waiting for topic list...", inner_w, self._attr("DIM"))
            return

        if height >= 7:
            self._put(
                win, 1, 1,
                f"{'TOPIC':<24} {'TYPE':<15} {'RATE':>8}",
                inner_w, curses.A_BOLD,
            )
            list_top = 2
            detail_row = height - 1
        elif height >= 5:
            list_top = 1
            detail_row = height - 1
        else:
            list_top = 1
            detail_row = None

        list_bottom = (height - 1) if detail_row is None else (height - 2)
        available = max(1, list_bottom - list_top + 1)
        if index < self.topic_offset:
            self.topic_offset = index
        if index >= self.topic_offset + available:
            self.topic_offset = index - available + 1
        self.topic_offset = max(0, min(self.topic_offset, max(0, len(topics) - 1)))

        for row_idx in range(available):
            idx = self.topic_offset + row_idx
            if idx >= len(topics):
                break
            name, type_ = topics[idx]
            rate = self.topic_rate_for(name)
            if name == "/tf":
                rate_text = "OK" if self.status.get("tf_map") else "--"
            elif rate is not None:
                rate_text = f"{rate:4.1f}Hz"
            else:
                rate_text = "--"
            short = type_.split("/")[-1]
            # Compact row for the 2:8 layout: keep topic + short type + rate.
            line = f"{name:<20} {short:<13} {rate_text:>8}"
            attr = curses.A_REVERSE if idx == index else (
                self._attr("SIM") if self.focus == "topics" else curses.A_NORMAL
            )
            self._put(win, list_top + row_idx, 1, line, inner_w, attr)

        if detail_row is not None and topics:
            detail_text = detail or topics[index][1]
            self._put(win, detail_row, 1, detail_text, inner_w, self._attr("DIM"))

    def _draw_log(self, win: curses.window, height: int, width: int) -> None:
        win.erase()
        win.box()
        inner_h = max(1, height - 2)
        inner_w = max(1, width - 2)

        with self.lock:
            watched = self.watched_topic
            topic_lines = list(self.topic_lines)
            detail = self.topic_detail

        if self.mode == "topics":
            if watched:
                title = f" TOPIC OUTPUT  {watched}  (l logs / h home) "
                win.addstr(0, 2, title[:max(1, width - 4)], curses.A_REVERSE | curses.A_BOLD)
                visible = topic_lines[-inner_h:]
                if not visible:
                    self._put(win, 1, 1, "Waiting for messages... (l logs / h home)", inner_w, self._attr("DIM"))
                else:
                    for row, text in enumerate(visible[:inner_h], start=1):
                        if ERR_RE.search(text):
                            attr = self._attr("ERROR")
                        elif WARN_RE.search(text):
                            attr = self._attr("WARN")
                        else:
                            attr = self._attr("SIM")
                        self._put(win, row, 1, text, inner_w, attr)
            else:
                win.addstr(0, 2, " TOPIC OUTPUT  (Enter = watch selected) ", curses.A_REVERSE | curses.A_BOLD)
                selected = self.selected_topic_name()
                if selected:
                    hint = f"Selected: {selected}  {detail or self.topic_type(selected)}"
                else:
                    hint = "Waiting for topic list..."
                self._put(win, 1, 1, hint, inner_w, self._attr("SIM"))
                self._put(win, 2, 1, "↑↓ select topic, Enter watch, l logs, h home", inner_w, self._attr("DIM"))
            return

        name = FILTERS[self.filter_index]
        flags = []
        flags.append("PAUSED" if self.paused else ("follow" if self.follow else "scroll"))
        if self.search:
            flags.append(f"search={self.search}")
        title = f" LOG STREAM  [{name}]  {'  '.join(flags)} "
        win.addstr(0, 2, title[:max(1, width - 4)], curses.A_REVERSE | curses.A_BOLD)

        lines = self.filtered_lines()
        if self.follow:
            visible = lines[-inner_h:]
        else:
            total = len(lines)
            end = max(0, total - self.scroll)
            start = max(0, end - inner_h)
            visible = lines[start:end]

        if not visible:
            hint = "Waiting for logs... start ./start.sh"
            self._put(win, 1, 1, hint, inner_w, self._attr("DIM"))
        else:
            for row, (text, comp, level) in enumerate(visible[:inner_h], start=1):
                if level == "ERROR":
                    attr = self._attr("ERROR")
                elif level == "WARN":
                    attr = self._attr("WARN")
                else:
                    attr = self._attr(COMP_COLOR.get(comp, "INFO"))
                self._put(win, row, 1, text, inner_w, attr)

    def _dump_state(self) -> None:
        try:
            with self.lock:
                data = {
                    "t": time.time(),
                    "lines": len(self.lines),
                    "counts": dict(self.counts),
                    "status": dict(self.status),
                }
            with open(self.state_dump, "a", encoding="utf-8") as stream:
                stream.write(json.dumps(data, default=str) + "\n")
        except Exception:
            pass

    def _draw_footer(self, stdscr: curses.window, height: int, width: int) -> None:
        message = self.get_message()
        if message:
            self._put(stdscr, height - 2, 0, message.ljust(width), width, self._attr("OK") | curses.A_REVERSE)
        else:
            self._put(stdscr, height - 2, 0, " " * width, width, curses.A_NORMAL)

        keys = " q quit | t topics | l logs | h home | Enter watch | S snap | Tab filter | ↑↓ scroll | r refresh "
        self._put(stdscr, height - 1, 0, keys.ljust(width), width, curses.A_REVERSE)

    def render(self, stdscr: curses.window) -> None:
        height, width = stdscr.getmaxyx()

        if height < 18 or width < 60:
            if self.last_size != (height, width):
                stdscr.clear()
                self.side_win = None
                self.topics_win = None
                self.log_win = None
                self.last_size = (height, width)
                self.last_mode = self.mode
            msg = f"Terminal too small: {width}x{height}, need >= 60x18 (80x24 recommended). Resize or press q."
            stdscr.move(0, 0)
            stdscr.clrtoeol()
            self._put(stdscr, 0, 0, msg, width, curses.A_BOLD)
            stdscr.noutrefresh()
            curses.doupdate()
            return

        panel_top = 3
        panel_height = height - panel_top - 2
        side_width = 26
        right_width = width - side_width
        if self.mode == "log":
            topics_h = 0
            log_h = panel_height
        elif self.mode == "topics":
            # Topic workspace: smaller selector, larger live message pane.
            topics_h = max(4, min(panel_height - 5, int(round(panel_height * 0.20))))
            log_h = panel_height - topics_h
        else:
            # HOME: topics and logs split 50/50.
            topics_h = (panel_height + 1) // 2
            log_h = panel_height - topics_h
        self.layout_topics_bottom = panel_top + topics_h

        need_rebuild = (
            self.last_size != (height, width)
            or self.last_mode != self.mode
            or self.log_win is None
            or (self.mode != "log" and self.topics_win is None)
        )
        if need_rebuild:
            stdscr.clear()
            self.side_win = curses.newwin(panel_height, side_width, panel_top, 0)
            if self.mode == "log":
                self.topics_win = None
                self.log_win = curses.newwin(log_h, right_width, panel_top, side_width)
            else:
                self.topics_win = curses.newwin(topics_h, right_width, panel_top, side_width)
                self.log_win = curses.newwin(log_h, right_width, panel_top + topics_h, side_width)
            self.last_size = (height, width)
            self.last_mode = self.mode

        # Clear only fixed header/footer rows; panels are persistent windows
        # updated with noutrefresh()/doupdate() in one flush.
        for row in (0, 1, 2, height - 2, height - 1):
            stdscr.move(row, 0)
            stdscr.clrtoeol()

        self._draw_header(stdscr, width)
        self._draw_sidebar(self.side_win, panel_height, side_width)
        if self.topics_win is not None:
            self._draw_topics(self.topics_win, topics_h, right_width)
        self._draw_log(self.log_win, log_h, right_width)
        self._draw_footer(stdscr, height, width)

        stdscr.noutrefresh()
        self.side_win.noutrefresh()
        if self.topics_win is not None:
            self.topics_win.noutrefresh()
        self.log_win.noutrefresh()
        curses.doupdate()

    # ----------------------------- input -----------------------------

    def prompt_search(self, stdscr: curses.window) -> None:
        height, _ = stdscr.getmaxyx()
        curses.echo()
        curses.curs_set(1)
        stdscr.nodelay(False)
        try:
            stdscr.move(height - 2, 0)
            stdscr.clrtoeol()
            stdscr.addstr(height - 2, 0, "search: ", curses.A_REVERSE)
            raw = stdscr.getstr(height - 2, 8, 60)
            self.search = raw.decode("utf-8", "replace").strip()
        except Exception:
            self.search = ""
        finally:
            curses.noecho()
            curses.curs_set(0)
            stdscr.nodelay(True)
            stdscr.timeout(200)
        self.follow = True
        self.scroll = 0

    def handle_key(self, stdscr: curses.window, ch: int) -> bool:
        if ch in (-1, curses.KEY_RESIZE):
            return True

        if ch == curses.KEY_MOUSE:
            try:
                _, _, my, _, bstate = curses.getmouse()
            except Exception:
                return True
            wheel_up = bool(bstate & curses.BUTTON4_PRESSED)
            wheel_down = bool(bstate & curses.BUTTON5_PRESSED)
            if not (wheel_up or wheel_down):
                return True
            step = -3 if wheel_up else 3
            if self.mode == "topics":
                self.move_topic(step)
            elif self.mode == "log":
                self.scroll_by(-step)
            else:
                if my < self.layout_topics_bottom:
                    self.move_topic(step)
                else:
                    self.scroll_by(-step)
            return True

        if ch == ord("q"):
            return False
        if ch == 27:
            # Ignore bare ESC: some terminals encode wheel events as ESC
            # sequences, and we must not switch modes while scrolling.
            return True
        if ch == ord("t"):
            self.mode = "topics"
            self.focus = "topics"
            self.set_message("TOPICS MODE (l logs, h home)", 2)
            return True
        if ch == ord("l"):
            if self.watched_topic:
                self.stop_watching()
            self.mode = "log"
            self.focus = "log"
            self.set_message("LOG MODE (t topics, h home)", 2)
            return True
        if ch == ord("h"):
            if self.watched_topic:
                self.stop_watching()
            self.mode = "home"
            self.focus = "log"
            self.set_message("HOME (t topics, l logs)", 2)
            return True
        if ch == ord("S"):
            self.take_snapshot()
            return True
        if ch in (10, 13, curses.KEY_ENTER):
            if self.mode in ("home", "topics"):
                self.watch_selected_topic()
                if self.watched_topic:
                    self.mode = "topics"
                    self.focus = "topics"
            return True

        if ch == 9:
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = (self.filter_index + 1) % len(FILTERS)
            self.mode = "log"
            self.focus = "log"
            self.follow = True
            self.scroll = 0
        elif ch == 353:
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = (self.filter_index - 1) % len(FILTERS)
            self.mode = "log"
            self.focus = "log"
            self.follow = True
            self.scroll = 0
        elif ord("1") <= ch <= ord("8"):
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = ch - ord("1")
            self.mode = "log"
            self.focus = "log"
            self.follow = True
            self.scroll = 0
        elif ch == ord("e"):
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = FILTERS.index("Errors")
            self.mode = "log"
            self.focus = "log"
        elif ch == ord("w"):
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = FILTERS.index("Warnings")
            self.mode = "log"
            self.focus = "log"
        elif ch == ord("a"):
            if self.watched_topic:
                self.stop_watching()
            self.filter_index = 0
            self.mode = "log"
            self.focus = "log"
        elif ch == ord("/"):
            if self.mode == "topics":
                self.set_message("search is for LOG mode; press l", 3)
            else:
                self.prompt_search(stdscr)
        elif ch == ord("p"):
            if self.mode == "topics":
                self.set_message("topic output follows live; press l for logs", 3)
            else:
                self.toggle_pause()
        elif ch == ord("f"):
            if self.mode == "topics":
                self.set_message("topic output follows live; press l for logs", 3)
            else:
                self.follow = not self.follow
                self.scroll = 0
                self.paused = False
                self.paused_snapshot = None
        elif ch in (curses.KEY_UP, ord("k")):
            if self.mode == "topics":
                self.move_topic(-1)
            else:
                self.scroll_by(1)
        elif ch in (curses.KEY_DOWN, ord("j")):
            if self.mode == "topics":
                self.move_topic(1)
            else:
                self.scroll_by(-1)
        elif ch == curses.KEY_PPAGE:
            if self.mode == "topics":
                self.move_topic(-5)
            else:
                self.page_by(1)
        elif ch == curses.KEY_NPAGE:
            if self.mode == "topics":
                self.move_topic(5)
            else:
                self.page_by(-1)
        elif ch == curses.KEY_HOME:
            if self.mode == "topics":
                self.move_topic(-100000)
            else:
                self.jump_top()
        elif ch == curses.KEY_END or ch == ord("G"):
            if self.mode == "topics":
                self.move_topic(100000)
            else:
                self.jump_tail()
        elif ch == ord("c"):
            if self.mode == "topics" and self.watched_topic:
                with self.lock:
                    self.topic_lines.clear()
            else:
                self.clear()
        elif ch == ord("r"):
            self.status_event.set()
            threading.Thread(target=self.refresh_topic_list, daemon=True).start()
            if self.selected_topic_name():
                threading.Thread(target=self.refresh_topic_detail, daemon=True).start()
            self.set_message("status/topics refresh requested", 2)
        return True

    # ----------------------------- main -----------------------------

    def run(self, stdscr: curses.window) -> None:
        curses.curs_set(0)
        stdscr.keypad(True)
        stdscr.nodelay(True)
        stdscr.timeout(200)
        try:
            curses.mousemask(curses.ALL_MOUSE_EVENTS | curses.REPORT_MOUSE_POSITION)
            curses.mouseinterval(0)
        except Exception:
            pass
        self._init_colors()

        if not self.demo:
            self.collector = LogCollector(self)
            self.collector.start()
            self.status_thread = threading.Thread(target=self.status_loop, daemon=True)
            self.status_thread.start()
            self.topic_thread = threading.Thread(target=self.topics_loop, daemon=True)
            self.topic_thread.start()

        try:
            while not self.stop_event.is_set():
                self.render(stdscr)
                ch = stdscr.getch()
                if not self.handle_key(stdscr, ch):
                    break
                if self.frames and self.frame_count >= self.frames - 1:
                    break
                self.frame_count += 1
                if self.state_dump and self.frame_count % 20 == 0:
                    self._dump_state()
        finally:
            self.stop_event.set()
            if self.collector is not None:
                self.collector.stop()
            if self.topic_watcher is not None:
                self.topic_watcher.stop()
            try:
                curses.curs_set(1)
            except Exception:
                pass


def main() -> None:
    parser = argparse.ArgumentParser(description="btop-style Go2 log dashboard")
    parser.add_argument("--demo", action="store_true", help="use fake data, no Docker/ROS")
    parser.add_argument("--frames", type=int, default=0, help="render N frames then exit (testing)")
    parser.add_argument("--state-dump", default="", help="append internal state as JSON lines (testing)")
    args = parser.parse_args()

    if not args.demo:
        if not sys.stdout.isatty():
            print("info_dashboard.py 需要交互式终端（stdout 不是 TTY）。")
            print("请在真实终端运行，或使用: ./info_manager.sh errors / snapshot")
            return
        term = os.environ.get("TERM", "")
        if term in ("", "dumb"):
            print(f"当前 TERM={term or 'unset'}，curses 无法稳定绘制。")
            print("先执行: export TERM=xterm-256color")
            print("或使用纯文本模式: ./info_manager.sh follow")
            return

    dashboard = Dashboard(demo=args.demo, frames=args.frames, state_dump=args.state_dump)
    try:
        curses.wrapper(dashboard.run)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
