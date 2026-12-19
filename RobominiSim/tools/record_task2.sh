#!/usr/bin/env bash
# 任务 2 证据采集：把"相机画面 + 实时显示"录成视频，存到 home 下。
#
# 产出（默认 ~/rune_evidence/）：
#   task2_display_<时间戳>.mp4   标注显示流（显示节点呈现的内容，含 HUD）
#   task2_raw_<时间戳>.mp4       原始相机流（证明"调用相机"本身）
#   task2_window_<时间戳>.mp4    屏幕实拍（有 ffmpeg + DISPLAY 时，证明"在窗口里实时显示"）
#   task2_rate.txt               相机帧率日志
#
# 用法：
#   bash tools/record_task2.sh              # 录 20 秒
#   bash tools/record_task2.sh 30           # 录 30 秒
#   bash tools/record_task2.sh 20 --window  # 同时录屏幕实拍（需要 ffmpeg + DISPLAY）
set -uo pipefail
DURATION="${1:-20}"
WANT_WINDOW=0
[[ "${2:-}" == "--window" ]] && WANT_WINDOW=1

OUT="${OUT_DIR:-$HOME/rune_evidence}"
mkdir -p "$OUT"
STAMP="$(date +%Y%m%d_%H%M%S)"

if ! ros2 topic list 2>/dev/null | grep -qx /camera/image_raw; then
  echo "❌ 没有 /camera/image_raw —— 先起仿真（终端 A）"; exit 1
fi
if ! ros2 topic list 2>/dev/null | grep -qx /vision/debug_image; then
  echo "⚠️ /vision/debug_image 不存在（视觉节点没起或 publish_debug=false）"
  echo "   将只录原始相机流；想看标注请先起 ros2 launch robomini_vision_cpp vision.launch.py"
fi

echo "=== 任务 2 录像 → $OUT ==="
echo "    时长 ${DURATION}s"

# 1) 帧率日志（实时性的量化证据）
echo "[1/3] 记录相机帧率..."
timeout 6 ros2 topic hz /camera/image_raw > "$OUT/task2_rate.txt" 2>&1 || true
grep -o 'average rate: [0-9.]*' "$OUT/task2_rate.txt" | tail -1 | sed 's/^/    /'

# 2) 标注显示流（这是"实时显示"的内容）
echo "[2/3] 录制标注显示流 ${DURATION}s ..."
ANNOTATED="$OUT/task2_display_$STAMP.mp4"
if ros2 topic list 2>/dev/null | grep -qx /vision/debug_image; then
  timeout "$DURATION" ros2 run robomini_vision_cpp debug_view --ros-args \
    -p annotated_topic:=/vision/debug_image \
    -p record_path:="$ANNOTATED" -p record_fps:=30.0 -p headless:=true \
    > "$OUT/task2_display_log.txt" 2>&1 || true
else
  echo "    （跳过：没有标注流）"; ANNOTATED=""
fi

# 3) 原始相机流（证明"调用相机"）
echo "[3/3] 录制原始相机流 ${DURATION}s ..."
RAW="$OUT/task2_raw_$STAMP.mp4"
timeout "$DURATION" ros2 run robomini_vision_cpp debug_view --ros-args \
  -p annotated_topic:=/camera/image_raw \
  -p record_path:="$RAW" -p record_fps:=30.0 -p headless:=true \
  > "$OUT/task2_raw_log.txt" 2>&1 || true

# 4) 可选：屏幕实拍
if [[ $WANT_WINDOW -eq 1 ]]; then
  if command -v ffmpeg >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
    echo "[附加] 屏幕实拍 ${DURATION}s（请保证 robomini vision 窗口在最前）..."
    WINDOW="$OUT/task2_window_$STAMP.mp4"
    ffmpeg -hide_banner -loglevel error -y -f x11grab -framerate 15 \
      -video_size "$(xdpyinfo 2>/dev/null | awk '/dimensions:/{print $2; exit}')" \
      -i "${DISPLAY}.0" -t "$DURATION" -pix_fmt yuv420p "$WINDOW" 2>/dev/null \
      && echo "    ✅ $WINDOW" || echo "    ⚠️ 屏幕实拍失败（可改用系统录屏）"
  else
    echo "    ⚠️ 无 ffmpeg 或 DISPLAY，跳过屏幕实拍"
  fi
fi

# 5) 检验文件
echo
echo "=== 结果 ==="
for f in "$ANNOTATED" "$RAW"; do
  [[ -n "$f" && -f "$f" ]] || continue
  SIZE=$(du -h "$f" | cut -f1)
  DUR=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f" 2>/dev/null | cut -d. -f1)
  echo "  ✅ $(basename "$f")  ${SIZE}  时长 ${DUR:-?}s"
done
echo
echo "播放检查：  ffplay -autoexit $OUT/task2_display_$STAMP.mp4"
echo "打包提交：  tar -czf ~/task2_evidence.tar.gz -C $(dirname "$OUT") $(basename "$OUT")"
