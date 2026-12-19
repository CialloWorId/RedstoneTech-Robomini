#!/usr/bin/env bash
# 降低仿真相机分辨率以提高帧率（无头 CPU 渲染 1280x720 通常只有 5~10 fps，
# 而我们的跟踪/前馈需要 ≥15 fps 才稳）。
#
# 用法：
#   bash tools/lower_camera_res.sh            # 默认 640x360（4 倍提速）
#   bash tools/lower_camera_res.sh 960 540    # 自定义
#   bash tools/lower_camera_res.sh --restore  # 从备份恢复
#
# 注意：
#  * 只改 assets/models/launcher/model.sdf 里 <sensor name="camera"> 的图像尺寸；
#  * 内参由 Gazebo 按 hFOV 自动换算，节点通过 /camera/camera_info 实时读取，
#    所以**不需要**改 config/aim_params.yaml；
#  * 改完必须重启仿真生效。
set -uo pipefail

SIM_ROOT="${SIM_ROOT:-$HOME/robomini_sim}"
SDF="$SIM_ROOT/assets/models/launcher/model.sdf"
W="${1:-640}"
H="${2:-360}"

[[ -f "$SDF" ]] || { echo "❌ 找不到 $SDF"; exit 1; }

if [[ "${1:-}" == "--restore" ]]; then
  LATEST=$(ls -t "$SDF".bak.* 2>/dev/null | head -1)
  [[ -n "$LATEST" ]] || { echo "❌ 没有备份可恢复"; exit 1; }
  cp "$LATEST" "$SDF"
  echo "✅ 已从 $LATEST 恢复"
  exit 0
fi

BAK="$SDF.bak.$(date +%Y%m%d_%H%M%S)"
cp "$SDF" "$BAK"
echo "备份: $BAK"

python3 - "$SDF" "$W" "$H" <<'PYEOF'
import re, sys
path, w, h = sys.argv[1], sys.argv[2], sys.argv[3]
text = open(path, encoding="utf-8").read()

# 只改 <sensor name="camera"> ... </sensor> 里的 image 尺寸
def patch(match):
    block = match.group(0)
    block = re.sub(r"<width>\s*\d+\s*</width>", f"<width>{w}</width>", block, count=1)
    block = re.sub(r"<height>\s*\d+\s*</height>", f"<height>{h}</height>", block, count=1)
    return block

new_text, n = re.subn(r'<sensor name="camera".*?</sensor>', patch, text, flags=re.S)
if n == 0:
    print("❌ 没找到 <sensor name=\"camera\"> 段")
    sys.exit(1)
open(path, "w", encoding="utf-8").write(new_text)
print(f"✅ 相机分辨率已改为 {w}x{h}")
PYEOF

echo
echo "当前相机段："
grep -A 10 'sensor name="camera"' "$SDF" | grep -E "<width>|<height>|horizontal_fov" | sed 's/^/  /'
echo
echo "下一步：重启仿真（分辨率只在启动时生效）"
echo "  cd $SIM_ROOT && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash"
echo "  ros2 launch robomini_sim sim.launch.py"
echo
echo "重启后用这条确认帧率： ros2 topic hz /camera/image_raw"
