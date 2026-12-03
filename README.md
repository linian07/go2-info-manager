# Go2 信息管理器 / go2-info-manager

A btop-style terminal dashboard for the **Unitree Go2 + Isaac Sim + ROS 2 Humble** simulation stack.

This is the **current Go2-specific version**, extracted from `go2_x5_sim_bundle`. It is not yet the generic ROS 2 tool; see [Scope](#scope) and [Roadmap](#roadmap).

## Features

- **Three modes**
  - `HOME`: topics and logs split 50/50
  - `TOPICS`: topic selector (about 20%) + live topic output (about 80%)
  - `LOG`: full-height log stream
- **Live topic list** from `ros2 topic list -t`, with type, rate and connection state (`CONNECTING` / `CONNECTED` / `OFFLINE`)
- **Live topic echo** with `--no-arr --truncate-length 80`, so point clouds and image arrays do not flood the terminal
- **Docker-aware log collection** (`docker compose logs -f`) with known-noise filtering
- **Colorized levels** and component filters: Sim / SLAM / Nav2 / Actions / TF
- **One-key diagnostic snapshot** (`S`) with Docker logs, ROS graph, `check_nav2.sh` output, ROS node logs and system info
- **Demo mode** (`./run.sh demo`) with fake data, no simulator required
- Pure Python standard library: no `pip install` needed

## Requirements

- Linux terminal with curses support (`TERM=xterm-256color` recommended), at least `60x18` (recommended `80x24`)
- Python 3.10+
- Docker + Docker Compose v2
- A running `go2_x5_sim_bundle` (Isaac Sim + `ros2-backend` + Nav2)

## Quick start

Clone this repository next to `go2_x5_sim_bundle`:

```text
/home/linian/dog/
├── go2_x5_sim_bundle/
└── go2-info-manager/
```

Start the simulation first:

```bash
cd /home/linian/dog/go2_x5_sim_bundle
./start.sh
```

Then start the dashboard:

```bash
cd /home/linian/dog/go2-info-manager
./run.sh
```

If the bundle is elsewhere:

```bash
export GO2_BUNDLE_DIR=/path/to/go2_x5_sim_bundle
./run.sh
```

Preview the UI without starting the simulator:

```bash
./run.sh demo
```

## Commands

```bash
./run.sh              # btop-style TUI
./run.sh demo         # fake data, no Docker/ROS
./run.sh follow       # plain text, all logs (noise filtered)
./run.sh errors       # plain text, errors/warnings with Chinese hints
./run.sh snapshot     # diagnostic report under logs/reports/
./run.sh where        # where the logs are
./run.sh check        # run check_nav2.sh
```

Direct entry points are also available:

```bash
python3 info_dashboard.py --demo
python3 info_dashboard.py --frames 2      # render two frames and exit (testing)
```

For the non-demo dashboard, prefer `./run.sh`: it sets `COMPOSE_FILE` and
`COMPOSE_PROJECT_NAME` for the bundle. If you run `python3 info_dashboard.py`
directly, export those variables first or run it from the bundle root.

## Keys

| Key | Action |
| --- | --- |
| `q` | quit |
| `t` | enter **TOPICS** mode |
| `l` | enter **LOG** mode (full logs) |
| `h` | return to **HOME** |
| `S` | save diagnostic snapshot |
| `Enter` | watch the selected topic (HOME/TOPICS) |
| `↑/↓` / mouse wheel | scroll topics or logs; never changes mode |
| `Tab` / `Shift-Tab` | cycle log filters |
| `1..8` | direct filter selection |
| `e` / `w` / `a` | Errors / Warnings / All |
| `/` | search current log filter |
| `p` / `f` | pause / resume log view |
| `c` | clear current log or topic output |
| `r` | refresh topics, rates and status |

## Topic output

TOPICS lists every topic discovered by `ros2 topic list -t` (about 78 in the full simulation). Select one and press `Enter`; the lower panel becomes:

```text
TOPIC OUTPUT /joint_states (l logs / h home)
header:
  stamp:
    sec: ...
```

The echo command used is:

```text
ros2 topic echo <topic> --no-arr --truncate-length 80 --qos-reliability best_effort
```

Arrays are suppressed and strings are truncated, so `/livox/lidar`, `/scan` and `/joint_states` are readable.

## Log locations

- Docker stdout:
  ```bash
  docker compose logs -f
  docker compose logs -f ros2-backend
  docker compose logs -f isaac-sim
  ```
  This disappears after `docker compose down`; take a snapshot first.
- ROS node logs: `go2_x5_sim_bundle/logs/ros2/` and `/root/.ros/log` inside the backend container
- Snapshots: `./logs/reports/report_<timestamp>/` plus a `.tar.gz`
- Isaac Sim: `docker compose logs isaac-sim`; container paths `/isaac-sim/kit/logs` or `$HOME/.nvidia-omniverse/logs`
- Map: `/tmp/go2_maps` inside `ros2-backend`

## Scope

This version assumes the Go2 bundle:

- Docker services: `isaac-sim`, `ros2-backend`
- ROS container: `ros2-backend`
- ROS setup:
  ```text
  source /opt/ros/humble/setup.bash
  source /opt/go2_ros2_ws/install/setup.bash
  ```
- Isaac health: `http://127.0.0.1:8766/health`
- Key topics: `/livox/lidar`, `/Odometry`, `/map`, `/nav_scan`, `/cmd_vel`, `/tf`
- Frames: `map -> base_link`, `odom -> base_link`
- Nav2 lifecycle nodes: planner/controller/BT/behavior/velocity smoother

It is **not** yet a generic ROS 2 tool. A config-driven version is planned.

## Files

```text
go2-info-manager/
├── info_dashboard.py   # curses TUI, topic list/watch, log stream
├── info_manager.sh     # plain-text views + diagnostic snapshot
├── check_nav2.sh      # staged self-check (Docker/ROS/SLAM/Nav2/TF)
├── run.sh             # launcher, points docker compose at the bundle
├── README.md
├── LICENSE
└── .gitignore
```

## Roadmap

- Extract config/source/check layers from the Go2-specific code
- Host ROS 2 mode (no Docker)
- Declarative checks: `http_json`, `topic_hz`, `topic_info`, `lifecycle`, `tf_chain`
- Generic profiles and auto-detection
- Optional `rclpy` backend for high-rate topics

## License

MIT. See [LICENSE](LICENSE).
