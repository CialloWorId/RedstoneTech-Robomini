#!/usr/bin/env bash
# 无 ROS 环境下的"预编译自检"：
#   1) 用 zig 编译器把**全部源码**编译一遍（只生成 .o，不链接、不运行）
#   2) 链接并运行 parity_dump，与已验证的 Python 实现逐条比对数学结果
#
# 前置（一次性）：
#   bash <cxxenv>/setup_cxx.sh
#   eval "$(bash <cxxenv>/setup_cxx.sh --env)"
#
# 用法：
#   bash tools/offline_compile_check.sh
#
# 退出码 0 = 全部源码可编译 + 数学一致。
set -uo pipefail

PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${ZIG:?未设置 ZIG，请先 eval \"\$(bash cxxenv/setup_cxx.sh --env)\"}"
: "${RV_CXXENV:?未设置 RV_CXXENV，同上}"

OBJ="$(mktemp -d)"
trap 'rm -rf "$OBJ"' EXIT

INC="-I$PKG/include -I$RV_CXXENV/overlay -I$RV_CXXENV/rosstub"
for d in "$RV_CXXENV"/ocv_src/modules/*/include; do
  [[ -d "$d" ]] && INC="$INC -I$d"
done

echo "=== 1. 逐文件编译（-Wall -Wextra） ==="
SOURCES=(
  src/config.cpp src/geometry.cpp src/detector.cpp src/solver.cpp
  src/tracker.cpp src/pipeline.cpp src/render.cpp
  src/auto_aim_node.cpp src/debug_view_node.cpp src/calib_recorder.cpp
  tools/parity_dump.cpp tools/synth_verify.cpp
)
FAIL=0
for f in "${SOURCES[@]}"; do
  printf '  %-26s ' "$(basename "$f")"
  if $ZIG c++ -std=c++17 -c -o "$OBJ/$(basename "$f" .cpp).o" \
        -Wall -Wextra -Wno-unused-parameter $INC "$PKG/$f" 2>"$OBJ/err.txt"; then
    echo "OK"
  else
    echo "FAIL"
    grep -E "error:" "$OBJ/err.txt" | head -5 | sed 's/^/      /'
    FAIL=$((FAIL + 1))
  fi
done

echo
echo "=== 2. 链接并运行 parity_dump（纯标准库，可真正执行） ==="
if $ZIG c++ -std=c++17 -O1 $INC \
      "$PKG/src/config.cpp" "$PKG/src/geometry.cpp" "$PKG/tools/parity_dump.cpp" \
      -o "$OBJ/parity_dump" 2>"$OBJ/link_err.txt"; then
  "$OBJ/parity_dump" > "$OBJ/parity.txt"
  python3 "$PKG/tools/compare_parity.py" "$PKG/tools/PARITY_EXPECTED.txt" "$OBJ/parity.txt" | tail -3
  PARITY=$?
else
  echo "  链接失败："
  head -5 "$OBJ/link_err.txt" | sed 's/^/      /'
  PARITY=1
fi

echo
if [[ $FAIL -eq 0 && $PARITY -eq 0 ]]; then
  echo "✅ 全部源码可编译 + 数学与已验证实现一致"
  echo "   （注意：这是"能编译"级验证；链接 OpenCV/rclcpp 与实机运行仍需在 ROS 环境里做）"
  exit 0
fi
echo "❌ 编译失败 $FAIL 个 / 数学对比 $([[ $PARITY -eq 0 ]] && echo 通过 || echo 失败)"
exit 1
