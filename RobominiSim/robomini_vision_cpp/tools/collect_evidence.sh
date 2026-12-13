#!/usr/bin/env bash
# 一键采集任务 1 与任务 2 的验收证据（仿真 + 视觉都在运行时执行）。
#
# 产出目录：~/robomini_evidence/<时间戳>/
#   task1_accuracy.txt        识别准确率（与裁判真值逐帧比对的一致率）
#   task1_raw_NNN.png         原始相机画面（证明来自相机）
#   task1_mask_NNN.png        灯条掩膜（证明提取逻辑）
#   task1_annotated_*.png     带标注的画面（红框 pending n=4 / 绿框 active n=2）
#   task1_annotated.mp4       标注画面录像（也可作为任务2 的显示证据）
#   task2_camera_rate.txt     相机帧率（ros2 topic hz 输出）
#   task2_window.mp4          窗口实拍（有 ffmpeg + DISPLAY 时自动录）
#   README.txt                每个文件证明什么、判据是什么
#
# 用法：
#   bash tools/collect_evidence.sh                 # 默认采集约 40 秒
#   bash tools/collect_evidence.sh blue 60         # side + 采集秒数
set -uo pipefail
SIDE="${1:-auto}"
DURATION="${2:-40}"

if [[ "$SIDE" == "auto" ]]; then
  if ros2 topic list 2>/dev/null | grep -qx /rune/red/state; then SIDE=red; else SIDE=blue; fi
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="$HOME/robomini_evidence/$STAMP"
mkdir -p "$OUT"

echo "=== 证据目录: $OUT ==="
echo "    side=$SIDE  采集时长=${DURATION}s"

if ! ros2 topic list 2>/dev/null | grep -qx /camera/image_raw; then
  echo "❌ 没有 /camera/image_raw —— 先起仿真（终端 A）"; exit 1
fi

# ---------------------------------------------------------------- 任务 2：帧率
echo "[1/5] 采集相机帧率（任务 2）..."
timeout 8 ros2 topic hz /camera/image_raw > "$OUT/task2_camera_rate.txt" 2>&1 || true
grep -o 'average rate: [0-9.]*' "$OUT/task2_camera_rate.txt" | tail -1 | sed 's/^/    /'

# ---------------------------------------------------------------- 任务 1：准确率
echo "[2/5] 采集识别准确率（任务 1，200 帧）..."
timeout 60 ros2 run robomini_vision_cpp accuracy_check --ros-args -p frames:=200 \
  > "$OUT/task1_accuracy.txt" 2>&1 || true
tail -6 "$OUT/task1_accuracy.txt" | sed 's/^/    /'

# ---------------------------------------------------------------- 任务 1：原始/掩膜帧
echo "[3/5] 采集原始帧与掩膜（任务 1）..."
timeout $((DURATION / 2)) ros2 run robomini_vision_cpp detect_probe \
  --ros-args -p rate_hz:=0.5 -p save_dir:="$OUT" > "$OUT/task1_detect_probe.log" 2>&1 || true
mv "$OUT"/probe_*_raw.png  "$OUT"/ 2>/dev/null || true
for f in "$OUT"/probe_*_raw.png; do
  [[ -f "$f" ]] && mv "$f" "${f/probe_/task1_raw_}"
done
for f in "$OUT"/probe_*_mask.png; do
  [[ -f "$f" ]] && mv "$f" "${f/probe_/task1_mask_}"
done
echo "    原始/掩膜帧: $(ls "$OUT"/task1_raw_*.png 2>/dev/null | wc -l) 组"

# ---------------------------------------------------------------- 任务 1+2：标注画面
echo "[4/5] 采集标注画面截图 + 录像（任务 1 标注 / 任务 2 显示）..."
timeout "$DURATION" ros2 run robomini_vision_cpp debug_view --ros-args \
  -p annotated_topic:=/vision/debug_image \
  -p save_snapshot_dir:="$OUT/snap" \
  -p snapshot_interval_s:=2.0 \
  -p record_path:="$OUT/task1_annotated.mp4" \
  -p record_fps:=15.0 \
  -p headless:=true > "$OUT/task1_display.log" 2>&1 || true
for f in "$OUT"/snap/*.png; do
  [[ -f "$f" ]] && mv "$f" "$OUT/task1_annotated_$(basename "$f" .png | sed 's/snap_//').png"
done
rmdir "$OUT/snap" 2>/dev/null
echo "    标注截图: $(ls "$OUT"/task1_annotated_*.png 2>/dev/null | wc -l) 张"

# ---------------------------------------------------------------- 任务 2：窗口实拍
echo "[5/5] 尝试录窗口实拍（任务 2，可选）..."
if command -v ffmpeg >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  timeout $((DURATION / 2)) ffmpeg -hide_banner -loglevel error -y \
    -f x11grab -video_size 1280x800 -i "$DISPLAY" \
    -t $((DURATION / 2)) "$OUT/task2_window.mp4" 2>/dev/null \
    && echo "    已录 task2_window.mp4" \
    || echo "    ⚠️ x11grab 失败（可手动用系统录屏代替）"
else
  echo "    ⚠️ 无 ffmpeg 或无 DISPLAY，跳过（可用系统录屏手动录）"
fi

# ---------------------------------------------------------------- 说明文件
cat > "$OUT/README.txt" <<EOF2
证据采集时间: $STAMP    side: $SIDE
================================================================

【任务 1：识别"待激活/已激活"两种灯效并标注】

task1_annotated_*.png
  带标注的画面截图。判据：
    · 待激活靶 = 红色框 + 红色十字 + 标签 "pending n=4"（全画面唯一）
    · 已激活靶 = 绿色框 + 标签 "active n=2"
    · 未激活靶 = 无框（灯灭，不误检）

task1_annotated.mp4
  标注画面的连续录像（可同时证明"实时刷新"，服务任务 2）。

task1_raw_*.png / task1_mask_*.png
  原始相机画面 + 灯条掩膜。证明"标注来自相机图像的阈值提取"，不是硬编码。

task1_accuracy.txt
  与裁判真值逐帧比对的数量一致率（**仅作验收，判决路径不使用真值**）。判据：
    pending 数量一致率 ≥ 90%  且  active 数量一致率 ≥ 90%

task1_detect_probe.log
  单帧诊断日志：blob 数量/面积、聚类、被拒绝原因、PnP 结果。

【任务 2：调用相机并实时显示相机画面】

task2_camera_rate.txt
  ros2 topic hz /camera/image_raw 的输出。判据：average rate ≥ 15 Hz。

task1_annotated.mp4
  即"实时显示"的内容（显示节点最终呈现的就是这条标注流）。

task2_window.mp4（如果有）
  显示器窗口实拍，直接证明"在窗口里实时显示"。

【复现命令】
  bash $0 $SIDE $DURATION

【通过标准汇总】
  □ 相机帧率 ≥ 15 Hz
  □ pending / active 一致率均 ≥ 90%
  □ 标注截图里 pending 唯一、active 若干、未激活无框
EOF2

echo
echo "=== 采集完成：$OUT ==="
ls -1 "$OUT" | sed 's/^/  /'
echo
echo "把整个目录打包发人：  tar -czf ~/task12_evidence.tar.gz -C $HOME/robomini_evidence $STAMP"
