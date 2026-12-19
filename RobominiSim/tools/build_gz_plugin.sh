#!/usr/bin/env bash
# 编译 robomini_sim 的 Gazebo 系统插件（gz_plugins/）。
#
# 为什么需要单独编译：gz_plugins 是**独立 CMake 工程**（不是 colcon 包），
# colcon build 不会碰它。没编它的症状：/camera/image_raw 有数据，但
# /rune/*/state、/launcher/*/state 全没有 → launcher_node 不发 /gimbal_to_vision。
#
# 为什么不用 apt 装 libgz-*-dev：ROS 2 Jazzy 用的是 **vendored gz**
# （/opt/ros/jazzy/opt/gz_*_vendor），apt 里没有这些 -dev 包名。
# 本脚本自动把这些前缀加进 CMAKE_PREFIX_PATH。
#
# 用法：
#   bash tools/build_gz_plugin.sh                  # 用 ~/robomini_sim
#   SIM_ROOT=/path/to/robomini_sim bash tools/build_gz_plugin.sh
set -uo pipefail

SIM_ROOT="${SIM_ROOT:-$HOME/robomini_sim}"
GZ_DIR="$SIM_ROOT/gz_plugins"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
JOBS="$(nproc 2>/dev/null || echo 4)"

echo "=== 0. 路径检查 ==="
[[ -f "$GZ_DIR/CMakeLists.txt" ]] || { echo "❌ 找不到 $GZ_DIR/CMakeLists.txt"; exit 1; }
echo "  仿真根目录: $SIM_ROOT"

echo "=== 1. 收集 CMake 前缀（ROS + vendored gz）==="
# ROS 的 setup.bash 会引用未定义变量（AMENT_TRACE_SETUP_FILES），
# 在 set -u 下会直接报 unbound variable —— 必须临时关掉 nounset
set +u
# shellcheck disable=SC1090
[[ -f "$ROS_SETUP" ]] && source "$ROS_SETUP"
set -u
PREFIXES=""
for d in /opt/ros/jazzy/opt/gz_*_vendor; do
  [[ -d "$d" ]] && PREFIXES="$d:$PREFIXES"
done
if [[ -z "$PREFIXES" ]]; then
  echo "  ⚠️ 没找到 /opt/ros/jazzy/opt/gz_*_vendor（可能是非 vendored 安装）"
else
  echo "  找到 $(echo "$PREFIXES" | tr ':' '\n' | grep -c .) 个 vendor 前缀"
fi
export CMAKE_PREFIX_PATH="${PREFIXES}${CMAKE_PREFIX_PATH:-}"
echo "  gz-sim8 配置: $(find /opt/ros/jazzy/opt $CMAKE_PREFIX_PATH -maxdepth 6 -name 'gz-sim8-config.cmake' 2>/dev/null | head -1)"

echo "=== 2. 配置 ==="
cmake -S "$GZ_DIR" -B "$GZ_DIR/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo 2>&1 | tail -15
if [[ ! -f "$GZ_DIR/build/CMakeCache.txt" ]]; then
  echo "❌ 配置失败。常见原因："
  echo "   - 找不到 gz-sim8（把 gz 的 cmake 目录加进 CMAKE_PREFIX_PATH）"
  echo "   - gz 版本不是 Harmonic/8（gz sim --versions 确认是 8.x）"
  exit 1
fi

echo "=== 3. 编译（-j$JOBS，首次约 1~2 分钟）==="
if ! cmake --build "$GZ_DIR/build" -j"$JOBS" 2>&1 | tail -25; then
  echo "❌ 编译失败，完整日志：cmake --build $GZ_DIR/build 2>&1 | less"
  exit 1
fi

echo "=== 4. 安装 ==="
cmake --install "$GZ_DIR/build" 2>&1 | tail -5

echo "=== 5. 验证 ==="
SO=$(ls "$GZ_DIR"/install/lib/librobomini*.so 2>/dev/null | head -1)
if [[ -n "$SO" ]]; then
  echo "  ✅ 插件已安装: $SO"
  echo
  echo "下一步：重启仿真（launch 会自动把该目录加进 GZ_SIM_SYSTEM_PLUGIN_PATH）"
  echo "  cd $SIM_ROOT && source $ROS_SETUP && source ros2_ws/install/setup.bash"
  echo "  ros2 launch robomini_sim sim.launch.py 2>&1 | tee /tmp/sim.log"
  echo "  grep -E 'RobominiSim|launcher_node|referee' /tmp/sim.log | head"
  exit 0
fi
echo "  ❌ 没生成 .so，检查 $GZ_DIR/install/lib/ 目录"
exit 1
