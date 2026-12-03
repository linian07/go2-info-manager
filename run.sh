#!/usr/bin/env bash
# Launcher for the Go2 information manager.
#
# It points `docker compose` at the go2_x5_sim_bundle compose file so the
# dashboard can be run from this repository instead of the bundle root.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [ -n "${GO2_BUNDLE_DIR:-}" ]; then
    BUNDLE="$GO2_BUNDLE_DIR"
elif [ -f "$ROOT/../docker-compose.yml" ]; then
    BUNDLE="$ROOT/.."
elif [ -f "$ROOT/../go2_x5_sim_bundle/docker-compose.yml" ]; then
    BUNDLE="$ROOT/../go2_x5_sim_bundle"
else
    echo "找不到 go2_x5_sim_bundle/docker-compose.yml。"
    echo "请设置 GO2_BUNDLE_DIR，例如："
    echo "  export GO2_BUNDLE_DIR=/home/linian/dog/go2_x5_sim_bundle"
    exit 1
fi

BUNDLE="$(cd "$BUNDLE" && pwd)"
export COMPOSE_FILE="${COMPOSE_FILE:-$BUNDLE/docker-compose.yml}"
export COMPOSE_PROJECT_NAME="${COMPOSE_PROJECT_NAME:-$(basename "$BUNDLE")}"

case "${1:-dashboard}" in
    dashboard|ui)
        exec python3 "$ROOT/info_dashboard.py"
        ;;
    demo)
        exec python3 "$ROOT/info_dashboard.py" --demo
        ;;
    follow|all|errors|snapshot|where)
        exec "$ROOT/info_manager.sh" "$1"
        ;;
    check)
        exec "$ROOT/check_nav2.sh"
        ;;
    help|-h|--help)
        cat <<EOF
用法: ./run.sh [命令]

  dashboard  启动 btop 风格 TUI（默认）
  demo       用假数据预览界面，不需要仿真
  follow     纯文本全部日志
  errors     纯文本错误/警告
  snapshot   生成诊断快照
  where      查看日志位置
  check      运行 check_nav2.sh

需要先启动 go2_x5_sim_bundle（./start.sh）。
如果 bundle 不在相邻目录，设置 GO2_BUNDLE_DIR。
EOF
        ;;
    *)
        echo "未知命令: $1"
        echo "运行 ./run.sh help 查看帮助"
        exit 1
        ;;
esac
