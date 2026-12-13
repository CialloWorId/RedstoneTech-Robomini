#!/usr/bin/env bash
# 任务 4 证据采集：跑四阶段时同步记录「命中流水 + 分阶段得分 + 展示视频」到 home 下。
#
# 产出（默认 ~/rune_evidence/）：
#   task4_hits.csv       每次命中一行（时间/靶号/有效性/得分/是否待激活靶/stage）
#   task4_stages.csv     每个阶段一行（起止分、得分增量、命中数、用时）
#   task4_summary.txt    汇总（各模式命中数、总分、扣分）
#   task4_full_run.mp4   标注显示流录像（展示视频素材）
#   task4_logger.log     记录器的终端输出
#
# 用法（仿真在跑、视觉以 control_mode:=2 开火）：
#   bash tools/record_task4.sh             # 记录 120 秒
#   bash tools/record_task4.sh 300         # 记录 5 分钟（跑完四阶段更稳）
set -uo pipefail
DURATION="${1:-120}"
OUT="${OUT_DIR:-$HOME/rune_evidence}"
mkdir -p "$OUT"
STAMP="$(date +%Y%m%d_%H%M%S)"

if ! ros2 topic list 2>/dev/null | grep -qx /rune/state; then
  echo "❌ 没有 /rune/state —— 先起仿真（终端 A）"; exit 1
fi
if ! ros2 topic list 2>/dev/null | grep -qx /vision_to_gimbal; then
  echo "⚠️ /vision_to_gimbal 不存在 —— 视觉节点没起，不会有命中"
  echo "   先跑： ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2"
fi

echo "=== 任务 4 记录 → $OUT （${DURATION}s）==="
echo "    提示：请确认终端 B 已用 control_mode:=2 开火"

# 1) 分阶段记录器（后台）
ros2 run robomini_vision_cpp stage_logger --ros-args -p csv_dir:="$OUT" \
  > "$OUT/task4_logger.log" 2>&1 &
LOGGER_PID=$!

# 2) 展示视频（后台）
if ros2 topic list 2>/dev/null | grep -qx /vision/debug_image; then
  ros2 run robomini_vision_cpp debug_view --ros-args \
    -p record_path:="$OUT/task4_full_run_$STAMP.mp4" -p record_fps:=30 -p headless:=true \
    > "$OUT/task4_video.log" 2>&1 &
  VIDEO_PID=$!
else
  VIDEO_PID=""
  echo "    ⚠️ 没有 /vision/debug_image，跳过录像"
fi

# 3) 等待
for ((i = 0; i < DURATION; i++)); do
  sleep 1
  if (( i % 10 == 0 )); then
    LINE=$(timeout 2 ros2 topic echo /rune/state --once 2>/dev/null | grep -E '^(stage|score):' | tr '\n' ' ')
    echo "  [${i}s] ${LINE}"
  fi
done

# 4) 收尾（SIGINT 让节点正常退出、写完 CSV）
echo "停止记录……"
kill -INT "$LOGGER_PID" 2>/dev/null || true
[[ -n "$VIDEO_PID" ]] && kill -INT "$VIDEO_PID" 2>/dev/null || true
sleep 3
kill -TERM "$LOGGER_PID" 2>/dev/null || true
[[ -n "$VIDEO_PID" ]] && kill -TERM "$VIDEO_PID" 2>/dev/null || true
wait 2>/dev/null || true

# 5) 结果
echo
echo "=== 结果 ==="
for f in task4_summary.txt task4_stages.csv task4_hits.csv; do
  [[ -f "$OUT/$f" ]] && echo "  ✅ $f" || echo "  ❌ 缺 $f（记录器可能没正常退出）"
done
[[ -f "$OUT/task4_stages.csv" ]] && { echo; echo "分阶段表："; column -s, -t < "$OUT/task4_stages.csv" | sed 's/^/  /'; }
[[ -f "$OUT/task4_summary.txt" ]] && { echo; sed 's/^/  /' "$OUT/task4_summary.txt"; }
VID=$(ls "$OUT"/task4_full_run_*.mp4 2>/dev/null | tail -1)
[[ -n "$VID" ]] && echo "  录像: $VID ($(du -h "$VID" | cut -f1))"

echo
echo "打包： tar -czf ~/task4_evidence.tar.gz -C $(dirname "$OUT") $(basename "$OUT")"
