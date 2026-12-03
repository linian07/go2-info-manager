#!/usr/bin/env bash
# One-shot health check for the Go2 SLAM + Nav2 simulation stack.
# Run from the bundle root: ./check_nav2.sh
set -uo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

ok()   { printf '  [ OK ] %s\n' "$*"; }
warn() { printf '  [WARN] %s\n' "$*"; }
fail() { printf '  [FAIL] %s\n' "$*"; }

ROS_ENV="source /opt/ros/humble/setup.bash; source /opt/go2_ros2_ws/install/setup.bash;"
run_ros() { docker compose exec -T ros2-backend bash -lc "${ROS_ENV} $*" 2>/dev/null; }
run_ros_all() { docker compose exec -T ros2-backend bash -lc "${ROS_ENV} $*" 2>&1; }

echo "==== Go2 Nav2 自检 $(date '+%H:%M:%S') ===="
echo

echo "[1] 容器"
if docker compose ps --services --status running 2>/dev/null | grep -qx ros2-backend; then
    ok "ros2-backend running"
else
    fail "ros2-backend 没运行；先执行 docker compose up -d"
    exit 1
fi
if docker compose ps --services --status running 2>/dev/null | grep -qx isaac-sim; then
    ok "isaac-sim running"
else
    warn "isaac-sim 没运行；ROS 话题不会有数据"
fi

echo
echo "[2] ROS 图隔离"
domain="$(docker compose exec -T ros2-backend printenv ROS_DOMAIN_ID 2>/dev/null | tr -d '\r' || true)"
localhost_only="$(docker compose exec -T ros2-backend printenv ROS_LOCALHOST_ONLY 2>/dev/null | tr -d '\r' || true)"
echo "       ROS_DOMAIN_ID=${domain:-?}  ROS_LOCALHOST_ONLY=${localhost_only:-unset}"
# CLI daemon can go stale after container restarts; refresh it once.
run_ros "ros2 daemon stop >/dev/null 2>&1 || true; ros2 daemon start >/dev/null 2>&1 || true" >/dev/null 2>&1 || true
nodes="$(run_ros "timeout 8 ros2 node list" || true)"
dups="$(echo "$nodes" | sort | uniq -d)"
if [ -n "$dups" ]; then
    warn "重复节点名: $(echo "$dups" | tr '\n' ' ')"
    if echo "$dups" | grep -qx '/robot_state_publisher' && echo "$nodes" | grep -q '/vk_arm'; then
        warn "重复 /robot_state_publisher 来自 sim 机械臂栈（vk_arm_*）；只要 map->odom->base_link 完整可忽略"
    fi
else
    ok "无重复节点名"
fi
if echo "$nodes" | grep -qx '/amcl'; then
    fail "发现 /amcl：同域里有另一套 ROS 系统，会抢 map->odom；检查 ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY"
else
    ok "无外部 /amcl"
fi
tf_pub="$(run_ros "timeout 5 ros2 topic info /tf -v" | grep -m1 'Publisher count' || true)"
if [ -n "$tf_pub" ]; then
    ok "/tf $tf_pub"
else
    warn "/tf 没有发布者"
fi

echo
echo "[3] Isaac Sim (/health)"
health="$(curl -fsS --max-time 3 http://127.0.0.1:8766/health 2>/dev/null || true)"
if echo "$health" | grep -q '"ok": true'; then
    ok "HTTP /health 可访问"
    echo "$health" | python3 -c 'import sys,json; d=json.load(sys.stdin); print("       step=%s paused=%s dof=%s" % (d.get("step_count"), d.get("paused"), d.get("dof_count")))' 2>/dev/null || true
    if echo "$health" | grep -q '"paused": true'; then
        warn "仿真处于 paused 状态"
    fi
else
    fail "HTTP /health 不可达；等 10-20s 或看 docker compose logs isaac-sim"
fi

echo
echo "[4] 传感器 / SLAM 话题"
for t in /livox/lidar /Odometry /map /nav_scan; do
    r="$(run_ros "timeout 4 ros2 topic hz $t" | grep -m1 'average rate' || true)"
    if [ -n "$r" ]; then
        ok "$t  $r"
    else
        case "$t" in
            /livox/lidar|/Odometry)
                warn "$t hz 未读到；若下面 /map 正常，可先忽略 CLI/daemon 抖动"
                ;;
            *)
                fail "$t 无数据"
                ;;
        esac
    fi
done
status="$(run_ros "timeout 3 ros2 topic echo /slam/status --once" || true)"
if echo "$status" | grep -q '"mode"'; then
    ok "/slam/status: $(echo "$status" | head -c 150)"
else
    warn "/slam/status 无数据"
fi

echo
echo "[5] 地图 / 代价地图尺寸"
for t in /map /global_costmap/costmap /local_costmap/costmap; do
    info="$(run_ros "timeout 6 ros2 topic echo $t --once --field info" || true)"
    w="$(echo "$info" | awk '/width:/{print $2; exit}')"
    h="$(echo "$info" | awk '/height:/{print $2; exit}')"
    if [ -n "${w:-}" ] && [ -n "${h:-}" ] && [ "$w" -gt 0 ] 2>/dev/null; then
        ok "$t ${w}x${h}"
    elif [ "$t" = "/local_costmap/costmap" ]; then
        warn "$t 暂未发布（controller 空闲时可能不刷；发目标后再看）"
    else
        fail "$t 未收到或尺寸为 0"
    fi
done

echo
echo "[6] TF"
tf_map_base="$(run_ros_all "timeout 8 ros2 run tf2_ros tf2_echo map base_link" || true)"
if echo "$tf_map_base" | grep -q 'Translation:'; then
    ok "map -> base_link"
else
    fail "map -> base_link 不存在（SLAM 还没初始化）"
fi
tf_odom_base="$(run_ros_all "timeout 8 ros2 run tf2_ros tf2_echo odom base_link" || true)"
if echo "$tf_odom_base" | grep -q 'Translation:'; then
    ok "odom -> base_link"
else
    fail "odom -> base_link 不存在"
fi

echo
echo "[7] Nav2 生命周期"
for n in planner_server controller_server bt_navigator behavior_server velocity_smoother; do
    st="$(run_ros "timeout 3 ros2 lifecycle get /$n" | head -1)"
    case "$st" in
        *active*) ok "$n: $st" ;;
        *) fail "$n: ${st:-未响应}" ;;
    esac
done

echo
echo "[8] Action / 控制"
if run_ros "ros2 action list" | grep -qx '/navigate_to_pose'; then
    ok "/navigate_to_pose 存在"
else
    fail "/navigate_to_pose 不存在"
fi
pub="$(run_ros "ros2 topic info /cmd_vel -v" | grep -m1 'Publisher count' || true)"
if [ -n "$pub" ]; then
    ok "/cmd_vel $pub"
else
    warn "/cmd_vel 无发布者"
fi
cmd="$(run_ros "timeout 2 ros2 topic echo /cmd_vel --once" || true)"
if [ -n "$cmd" ]; then
    ok "/cmd_vel 最近有输出"
else
    warn "/cmd_vel 当前静止（没有目标或 controller 没输出）"
fi
estop="$(run_ros "timeout 2 ros2 topic echo /estop --once" || true)"
if echo "$estop" | grep -q 'data: true'; then
    fail "/estop=true，急停中"
else
    ok "/estop 未触发"
fi

echo
echo "判断顺序:"
echo "  1. /livox/lidar 没数据 -> 仿真/雷达，不是 Nav2"
echo "  2. /Odometry 没数据 -> FAST-LIO2 没起来"
echo "  3. /map 0x0 -> SLAM 还没建好，先别点 Nav2 Goal"
echo "  4. /nav_scan 没数据 -> 查 /slam/live_cloud 或改用 /scan"
echo "  5. Nav2 lifecycle 非 active -> docker compose logs -f ros2-backend"
echo "  6. Nav2 active 但狗不动 -> 看 bt_navigator/planner_server/controller_server 日志和 /cmd_vel"
