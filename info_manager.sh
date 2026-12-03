#!/usr/bin/env bash
# Go2 + Nav2 information manager.
#
#   ./info_manager.sh              # interactive menu
#   ./info_manager.sh follow       # live all services, noise filtered
#   ./info_manager.sh errors       # live ERROR/WARN only, with Chinese hints
#   ./info_manager.sh sim          # Isaac Sim log
#   ./info_manager.sh slam         # FAST-LIO + dog_slam_mapper
#   ./info_manager.sh nav2         # Nav2 planner/controller/BT/costmap
#   ./info_manager.sh actions      # follow_line / pass_l_corner
#   ./info_manager.sh tf           # TF / transform / odom
#   ./info_manager.sh snapshot     # save a diagnostic report under logs/reports/
#   ./info_manager.sh where        # print log locations
#   ./info_manager.sh status       # run ./check_nav2.sh
#
set -uo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

LOG_DIR="$ROOT/logs"
REPORT_DIR="$LOG_DIR/reports"
mkdir -p "$LOG_DIR/ros2" "$REPORT_DIR"

# Lines that are known Isaac/Nav2 chatter. They are hidden by default so the
# useful messages are readable; use "follow" without filtering if you need them.
NOISE='TF_OLD_DATA|Possible reasons are listed|buffer_core\.cpp|A few render frames may be required|Annotator .* returned None|texture streaming|material:binding not found|DLSS increasing input dimensions|IsaacCreateRTXLidarScanBuffer is deprecated|frameSkipCount input is deprecated|Forcing fy to fx|Reading from targetPrim is deprecated|Deprecated: direct use of ITimeline|GLFW initialization failed|Failed to startup plugin carb.windowing|attribute material:binding not found|Requesting texture to use texture streaming|OmniHub|Hub encountered error|Hub failed to launch|carb.omniclient|Authorization required, but no authorization protocol specified'

ERR_PAT='ERROR|FATAL|Failed|failed|abort|aborted|died|exception|Timed out|out of bounds|no map received|No point, skip|Goal rejected|Goal failed|!rclpy|Authorization required|could not connect to display|process has died|controller_server.*Failed|planner_server.*Failed'

ok()   { printf '  [ OK ] %s\n' "$*"; }
warn() { printf '  [WARN] %s\n' "$*"; }
fail() { printf '  [FAIL] %s\n' "$*"; }

compose_running() {
    docker compose ps --services --status running 2>/dev/null | grep -qx "$1"
}

any_running() {
    docker compose ps -q 2>/dev/null | grep -q .
}

colorize() {
    if [ -t 1 ]; then
        awk '{
            if ($0 ~ /\[ERROR\]|ERROR|FATAL|Failed|failed|abort|died|exception/) {
                printf "\033[31m%s\033[0m\n", $0
            } else if ($0 ~ /\[WARN\]|WARN|Warning/) {
                printf "\033[33m%s\033[0m\n", $0
            } else {
                print
            }
            fflush()
        }'
    else
        cat
    fi
}

annotate() {
    awk '{
        hint = ""
        if ($0 ~ /no map received|Robot is out of bounds/) {
            hint = "地图未就绪：等 /map 建好再发目标"
        } else if ($0 ~ /Timed out waiting for transform/) {
            hint = "TF 未就绪：检查 map->odom 和 odom->base_link"
        } else if ($0 ~ /No point, skip this scan/) {
            hint = "雷达没点：检查 /livox/lidar 和仿真是否在跑"
        } else if ($0 ~ /!rclpy\.ok\(\)/) {
            hint = "ROS CLI daemon 坏了：ros2 daemon stop && ros2 daemon start"
        } else if ($0 ~ /process has died/) {
            hint = "子进程崩溃：看它上一行和完整日志"
        } else if ($0 ~ /rviz2|qt\.qpa\.xcb|could not connect to display/) {
            hint = "RViz X11 授权：用 ./start.sh 或 xhost"
        } else if ($0 ~ /Goal rejected|Goal failed|Goal aborted|aborted/) {
            hint = "目标被拒/失败：目标要在白色自由区且 /map 已就绪"
        } else if ($0 ~ /TF_OLD_DATA/) {
            hint = "TF 冲突：检查是否有同域其他 ROS 系统"
        } else if ($0 ~ /controller_server.*Failed|planner_server.*Failed/) {
            hint = "规划/控制失败：看 costmap 和目标点"
        }
        if (hint != "") {
            printf "%s  <-- %s\n", $0, hint
        } else {
            print
        }
        fflush()
    }'
}

follow_all() {
    if ! any_running; then
        fail "容器没运行；先 ./start.sh 或 docker compose up -d"
        return 1
    fi
    echo "实时日志（已过滤 Isaac/TF 噪音；Ctrl-C 退出）"
    docker compose logs -f --no-color --timestamps --tail=200 2>&1 \
        | grep -Ev --line-buffered "$NOISE" \
        | colorize
}

follow_errors() {
    if ! any_running; then
        fail "容器没运行；先 ./start.sh 或 docker compose up -d"
        return 1
    fi
    echo "实时 ERROR/WARN（带中文原因；没有匹配时保持空白，Ctrl-C 退出）"
    docker compose logs -f --no-color --timestamps --tail=1000 2>&1 \
        | grep -Ei --line-buffered "$ERR_PAT" \
        | grep -Ev --line-buffered "$NOISE" \
        | colorize \
        | annotate
}

follow_component() {
    local what="$1"
    local service="ros2-backend"
    local pattern=''

    case "$what" in
        sim)
            service="isaac-sim"
            pattern='.*'
            ;;
        slam)
            pattern='laser_mapping|fast_lio|FAST-LIO|dog_slam_mapper|slam_mapper|Odometry|cloud_registered|scan_count|ext_align|No point'
            ;;
        nav2)
            pattern='planner_server|controller_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|global_costmap|local_costmap|navigate_to_pose|Goal'
            ;;
        actions)
            pattern='follow_line|pass_l_corner|dog_autonomy_actions'
            ;;
        tf)
            pattern='TF_|transform|map->|odom|costmap'
            ;;
        *)
            echo "未知组件: $what"
            return 1
            ;;
    esac

    if ! compose_running "$service"; then
        fail "$service 没运行"
        return 1
    fi
    echo "实时 $what 日志（Ctrl-C 退出）"
    docker compose logs -f --no-color --timestamps --tail=300 "$service" 2>&1 \
        | grep -Ei --line-buffered "$pattern" \
        | grep -Ev --line-buffered "$NOISE" \
        | colorize \
        | annotate
}

where_logs() {
    cat <<EOF
日志位置：

1. Docker 容器 stdout（最常用）
   docker compose logs -f
   docker compose logs -f ros2-backend
   docker compose logs -f isaac-sim
   注意：docker compose down 删除容器后，这部分日志会消失；重要现场先运行
   ./info_manager.sh snapshot

2. ROS 2 节点日志（每个节点一个文件）
   宿主机持久化目录: $LOG_DIR/ros2
   容器内目录:       /root/.ros/log
   查看最新:
     docker compose exec ros2-backend bash -lc 'ls -lt /root/.ros/log | head'
   ROS 官方 GUI:
     docker compose exec ros2-backend rqt_console   # 镜像里安装了才能用

3. Isaac Sim 日志
   docker compose logs isaac-sim
   容器内通常在 /isaac-sim/kit/logs 或 \$HOME/.nvidia-omniverse/logs；
   具体路径会随 Isaac 配置变化，snapshot 会把 Docker stdout 一起保存。

4. 诊断快照
   $REPORT_DIR/
   每次 snapshot 生成一个 report_时间戳/，包含：
     SUMMARY.txt            中文总结和常见问题判断
     docker-all.log         两个容器的原始 Docker 日志
     errors-curated.log     过滤噪音后的错误/警告
     ros-graph.txt          topics/nodes/lifecycle/map/costmap/TF
     check_nav2.txt         分阶段自检结果
     ros-logs/              ROS 节点日志（如果容器还在）
     nvidia-smi.txt / docker-stats.txt / disk.txt

5. 地图
   容器内 /tmp/go2_maps；ros2-backend 删除后可能丢失，重要地图先另存。
EOF
}

snapshot() {
    local report="$REPORT_DIR/report_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$report"

    echo "正在收集日志到 $report ..."

    docker compose ps > "$report/containers.txt" 2>&1 || true
    docker compose logs --no-color --timestamps --tail=8000 > "$report/docker-all.log" 2>&1 || true
    docker compose logs --no-color --timestamps --tail=4000 isaac-sim > "$report/isaac-sim.log" 2>&1 || true
    docker compose logs --no-color --timestamps --tail=4000 ros2-backend > "$report/ros2-backend.log" 2>&1 || true

    grep -Ei "$ERR_PAT" "$report/docker-all.log" > "$report/errors-warnings.log" 2>/dev/null || true
    grep -Ev "$NOISE" "$report/errors-warnings.log" | annotate > "$report/errors-curated.log" 2>/dev/null || true

    nvidia-smi > "$report/nvidia-smi.txt" 2>&1 || true
    docker stats --no-stream > "$report/docker-stats.txt" 2>&1 || true
    df -h > "$report/disk.txt" 2>&1 || true
    uname -a > "$report/system.txt" 2>&1 || true

    if compose_running ros2-backend; then
        docker compose exec -T ros2-backend bash -lc '
            source /opt/ros/humble/setup.bash
            source /opt/go2_ros2_ws/install/setup.bash
            echo "== ROS_DOMAIN_ID =="; echo "$ROS_DOMAIN_ID"
            echo "== topics =="; timeout 8 ros2 topic list
            echo "== nodes =="; timeout 8 ros2 node list
            echo "== lifecycle =="
            for n in planner_server controller_server bt_navigator behavior_server velocity_smoother; do
                printf "%-20s " "$n"
                timeout 3 ros2 lifecycle get "/$n" 2>&1 | head -1
            done
            echo "== /map info =="; timeout 4 ros2 topic echo /map --once --field info
            echo "== global costmap info =="; timeout 4 ros2 topic echo /global_costmap/costmap --once --field info
            echo "== local costmap info =="; timeout 4 ros2 topic echo /local_costmap/costmap --once --field info
            echo "== TF map->base_link =="; timeout 5 ros2 run tf2_ros tf2_echo map base_link
            echo "== TF odom->base_link =="; timeout 5 ros2 run tf2_ros tf2_echo odom base_link
        ' > "$report/ros-graph.txt" 2>&1 || true

        docker cp go2_x5_ros2_backend:/root/.ros/log "$report/ros-logs" 2>/dev/null || true
    else
        echo "ros2-backend 未运行；跳过 ROS graph 快照。" > "$report/ros-graph.txt"
    fi

    ./check_nav2.sh > "$report/check_nav2.txt" 2>&1 || true

    local err_count warn_count check_fail check_warn
    err_count="$(grep -cE '\[ERROR\]|ERROR|FATAL' "$report/errors-warnings.log" 2>/dev/null || true)"
    warn_count="$(grep -cE '\[WARN\]|WARN|Warning' "$report/errors-warnings.log" 2>/dev/null || true)"
    check_fail="$(grep -c '\[FAIL\]' "$report/check_nav2.txt" 2>/dev/null || true)"
    check_warn="$(grep -c '\[WARN\]' "$report/check_nav2.txt" 2>/dev/null || true)"
    [ -n "$err_count" ] || err_count=0
    [ -n "$warn_count" ] || warn_count=0
    [ -n "$check_fail" ] || check_fail=0
    [ -n "$check_warn" ] || check_warn=0

    {
        echo "Go2 诊断快照 $(date '+%Y-%m-%d %H:%M:%S')"
        echo "目录: $report"
        echo
        echo "== 容器 =="
        docker compose ps --format "table {{.Name}}\t{{.Status}}" 2>/dev/null || true
        echo
        echo "== 错误/警告 =="
        echo "原始日志: ERROR: $err_count 条, WARN: $warn_count 条"
        echo "当前自检: FAIL: $check_fail 项, WARN: $check_warn 项（详见 check_nav2.txt）"
        if [ "$check_fail" -gt 0 ]; then
            echo
            echo "== 当前 FAIL =="
            grep '\[FAIL\]' "$report/check_nav2.txt" 2>/dev/null || true
        fi
        if [ "$check_warn" -gt 0 ]; then
            echo
            echo "== 当前 WARN =="
            grep '\[WARN\]' "$report/check_nav2.txt" 2>/dev/null || true
        fi
        echo
        echo "== 常见问题判断 =="
        echo "以下是日志中出现过的历史模式（启动阶段也会触发）；当前状态以上面的自检为准。"

        local found=0
        hint() {
            local pat="$1"
            local text="$2"
            if grep -Eq "$pat" "$report/errors-curated.log" 2>/dev/null; then
                echo "  - $text"
                found=1
            fi
        }
        hint 'no map received|out of bounds' "地图未就绪：等 /map，不要过早点 Nav2 Goal"
        hint 'Timed out waiting for transform' "TF 未就绪：检查 map->odom / odom->base_link"
        hint 'No point, skip this scan' "雷达没点：检查 /livox/lidar 和 Isaac Sim"
        hint '!rclpy\.ok\(\)' "ROS CLI daemon 坏了：ros2 daemon stop && ros2 daemon start"
        hint 'process has died' "子进程崩溃：看 docker-all.log 里对应进程的上下文"
        hint 'rviz2.*(Authorization|could not connect)|qt\.qpa\.xcb' "RViz X11 授权：用 ./start.sh 或 xhost"
        hint 'Goal rejected|Goal failed|Goal aborted|aborted' "目标失败：目标在障碍/未知区，或地图没就绪"
        hint 'controller_server.*Failed|planner_server.*Failed' "规划/控制失败：看 costmap 和目标点"
        hint 'TF_OLD_DATA' "TF 冲突：同域可能有另一套 ROS 系统；查 ROS_DOMAIN_ID"
        if [ "$found" -eq 0 ]; then
            echo "  - 未发现常见错误模式；把整个 report 目录发出来一起看"
        fi
        echo
        echo "== 文件 =="
        find "$report" -maxdepth 2 -type f -printf '%10s  %p\n' 2>/dev/null | sort -n | tail -30
    } > "$report/SUMMARY.txt"

    tar -czf "$report.tar.gz" -C "$REPORT_DIR" "$(basename "$report")" 2>/dev/null || true

    echo
    echo "快照完成:"
    echo "  $report/SUMMARY.txt"
    echo "  压缩包: $report.tar.gz"
    echo
    sed -n '1,80p' "$report/SUMMARY.txt"
}

menu() {
    if [ ! -t 0 ]; then
        usage
        exit 0
    fi
    while true; do
        echo
        echo "================ Go2 日志管理器 ================"
        echo "1) 实时全部（过滤 Isaac/TF 噪音）"
        echo "2) 实时 ERROR/WARN（带中文原因）"
        echo "3) 查看仿真 Isaac Sim"
        echo "4) 查看 SLAM / FAST-LIO / mapper"
        echo "5) 查看 Nav2 规划/控制"
        echo "6) 查看 follow_line / pass_l_corner"
        echo "7) 查看 TF / odom"
        echo "8) 生成诊断快照（推荐，卡住时先跑）"
        echo "9) 查看日志位置"
        echo "10) 运行 check_nav2.sh 自检"
        echo "11) btop 风格可视化面板（推荐）"
        echo "0) 退出"
        echo "================================================="
        read -rp "选择: " choice
        case "$choice" in
            1) follow_all ;;
            2) follow_errors ;;
            3) follow_component sim ;;
            4) follow_component slam ;;
            5) follow_component nav2 ;;
            6) follow_component actions ;;
            7) follow_component tf ;;
            8) snapshot ;;
            9) where_logs ;;
            10) ./check_nav2.sh ;;
            11) python3 "$ROOT/info_dashboard.py" ;;
            0) exit 0 ;;
            *) echo "无效选择" ;;
        esac
    done
}

usage() {
    cat <<EOF
用法: ./info_manager.sh [命令]

命令:
  dashboard        btop 风格可视化面板
  follow / all     实时全部，过滤已知噪音
  errors           实时 ERROR/WARN，带中文原因
  sim              仿真 Isaac Sim
  slam             FAST-LIO / dog_slam_mapper
  nav2             Nav2 planner/controller/BT/costmap
  actions          follow_line / pass_l_corner
  tf               TF / odom / transform
  snapshot         生成诊断快照到 logs/reports/
  where            日志位置
  status           运行 check_nav2.sh
  无参数           交互菜单
EOF
}

case "${1:-}" in
    dashboard)
        if [ ! -t 1 ] || [ "${TERM:-dumb}" = "dumb" ]; then
            echo "当前终端不支持 curses 面板（TERM=${TERM:-unset}）。"
            echo "改用纯文本全量日志；需要 TUI 请先 export TERM=xterm-256color"
            exec "$ROOT/info_manager.sh" follow
        fi
        python3 "$ROOT/info_dashboard.py"
        ;;
    follow|all) follow_all ;;
    errors) follow_errors ;;
    sim|slam|nav2|actions|tf) follow_component "$1" ;;
    snapshot) snapshot ;;
    where) where_logs ;;
    status) ./check_nav2.sh ;;
    ""|menu) menu ;;
    -h|--help) usage ;;
    *)
        echo "未知命令: $1"
        usage
        exit 1
        ;;
esac
