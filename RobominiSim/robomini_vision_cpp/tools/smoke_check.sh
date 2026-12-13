#!/usr/bin/env bash
# 环境冒烟检查（C++ 版）：确认仿真在跑、视觉该看到的话题都在、频率正常。
#
# 用法：
#   source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
#   bash tools/smoke_check.sh [side]        # side 默认 blue
#
# 每项打印 PASS/FAIL；任何 FAIL 都先按 TUTORIAL_CPP.md 第 12 节排查，别急着开控制。

set -uo pipefail
SIDE="${1:-blue}"
FAIL=0

ok()   { echo "  [PASS] $*"; }
bad()  { echo "  [FAIL] $*"; FAIL=$((FAIL + 1)); }
info() { echo "  [INFO] $*"; }

need_topic() {
  if ros2 topic list 2>/dev/null | grep -qx "$1"; then ok "话题存在 $1"; else bad "缺少话题 $1"; fi
}

check_rate() {
  local topic="$1" low="$2" high="$3" out avg
  out=$(timeout 6 ros2 topic hz "$topic" 2>/dev/null | tail -3 | tr -d '\r')
  if [[ -z "$out" ]]; then bad "$topic 没有数据（6 s 内没收到）"; return; fi
  avg=$(echo "$out" | grep -o 'average rate: [0-9.]*' | tail -1 | awk '{print $3}')
  if [[ -z "$avg" ]]; then info "$topic 有数据但取不到频率"; return; fi
  if awk -v v="$avg" -v lo="$low" -v hi="$high" 'BEGIN{exit !(v>=lo && v<=hi)}'; then
    ok "$topic 频率 ${avg} Hz（期望 ${lo}~${hi}）"
  else
    bad "$topic 频率 ${avg} Hz，期望 ${lo}~${hi} Hz"
  fi
}

echo "=== 1. ROS 2 与工作区 ==="
if ! command -v ros2 >/dev/null 2>&1; then bad "找不到 ros2（先 source /opt/ros/jazzy/setup.bash）"; exit 1; fi
ok "ros2 命令可用"
if ros2 pkg prefix robomini_vision_cpp >/dev/null 2>&1; then ok "robomini_vision_cpp 已编译"; else bad "robomini_vision_cpp 未找到（colcon build 了吗？source 了吗？）"; fi
if ros2 pkg prefix robomini_interfaces >/dev/null 2>&1; then ok "robomini_interfaces 已编译"; else bad "robomini_interfaces 未找到"; fi

echo "=== 1b. Gazebo 系统插件（缺它就没有 /rune/*、/launcher/* 逻辑）==="
SO=$(ls "$HOME"/robomini_sim/gz_plugins/install/lib/librobomini*.so 2>/dev/null | head -1)
if [[ -n "$SO" ]]; then
  ok "插件已安装 $SO"
else
  bad "插件未编译安装 —— 先跑: cd ~/robomini_sim && scripts/build.sh"
fi

echo "=== 2. 仿真本体 ==="
need_topic /clock
need_topic /camera/image_raw
need_topic /camera/camera_info
need_topic /gimbal_to_vision
need_topic "/rune/${SIDE}/state"

echo "=== 3. 频率 ==="
check_rate /clock 200 4000   # Gazebo 每物理步发一次时钟（~1000 Hz 正常）
check_rate /camera/image_raw 50 70
check_rate /gimbal_to_vision 50 150

echo "=== 4. 内参与云台反馈采样 ==="
if ros2 topic list | grep -qx /camera/camera_info; then
  fx=$(timeout 6 ros2 topic echo /camera/camera_info --once 2>/dev/null | awk '/^k:/{flag=1;next} flag&&NF{print $1; exit}')
  if [[ -n "$fx" && "$fx" != "0.0" ]]; then ok "camera_info 的 fx = $fx"; else bad "camera_info 里 fx 取不到或为 0"; fi
fi
if ros2 topic list | grep -qx /gimbal_to_vision; then
  bullet=$(timeout 6 ros2 topic echo /gimbal_to_vision --once 2>/dev/null | awk '/bullet_speed:/{print $2}')
  if [[ -n "$bullet" ]]; then ok "gimbal_to_vision.bullet_speed = $bullet m/s"; else bad "gimbal_to_vision 采样失败"; fi
fi

echo "=== 5. 视觉节点 ==="
if ros2 node list 2>/dev/null | grep -q robomini_auto_aim; then
  ok "robomini_auto_aim 已启动"
  if ros2 topic list | grep -qx /vision_to_gimbal; then check_rate /vision_to_gimbal 10 70; else bad "/vision_to_gimbal 未出现"; fi
else
  info "robomini_auto_aim 未启动（还没起视觉节点，属于正常）"
fi

echo
if [[ $FAIL -eq 0 ]]; then echo "✅ 冒烟检查全部通过，可以进入下一步"; exit 0; fi
echo "❌ 有 ${FAIL} 项未通过，先按 TUTORIAL_CPP.md 第 12 节排查"; exit 1
