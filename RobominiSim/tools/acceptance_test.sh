#!/usr/bin/env bash
# 一体化验收：按考核的 4 个任务逐项体检，输出 PASS/FAIL 汇总表。
#
# 用法（仿真 + 视觉都在跑）：
#   bash tools/acceptance_test.sh            # 自动识别 side
#   bash tools/acceptance_test.sh red
#   bash tools/acceptance_test.sh blue --accuracy 60   # 额外跑 60 帧识别准确率
#
# 退出码 0 = 自动项全部通过。
set -uo pipefail
SIDE="${1:-auto}"
ACC_FRAMES=""
[[ "${2:-}" == "--accuracy" ]] && ACC_FRAMES="${3:-60}"

PASS=0; FAIL=0; MANUAL=0
declare -a ROWS
row() { ROWS+=("$(printf '%-6s | %-30s | %s' "$1" "$2" "$3")"); }
ok()   { row "PASS" "$1" "$2"; PASS=$((PASS+1)); }
bad()  { row "FAIL" "$1" "$2"; FAIL=$((FAIL+1)); }
todo() { row "人工" "$1" "$2"; MANUAL=$((MANUAL+1)); }

rate_of() { timeout 6 ros2 topic hz "$1" 2>/dev/null | grep -o 'average rate: [0-9.]*' | tail -1 | awk '{print $3}'; }
field_1() { timeout 3 ros2 topic echo "$1" --field "$2" 2>/dev/null | head -1 | tr -d '\r'; }
has_topic() { ros2 topic list 2>/dev/null | grep -qx "$1"; }
has_node() { ros2 node list 2>/dev/null | grep -qx "$1"; }

if [[ "$SIDE" == "auto" ]]; then
  if has_topic /rune/red/state; then SIDE=red; else SIDE=blue; fi
fi
echo "验收 side = $SIDE"
echo

# ---------------------------------------------------------------- 前置环境
SO=$(ls "$HOME"/robomini_sim/gz_plugins/install/lib/librobomini*.so 2>/dev/null | head -1)
if [[ -n "$SO" ]]; then ok "gz 系统插件已安装" "$(basename "$SO")"; else bad "gz 系统插件" "缺 .so，见 §4.5"; fi

for n in /launcher_node /rune_referee /ros_gz_bridge /robomini_auto_aim; do
  if has_node "$n"; then ok "节点 $n" "运行中"; else bad "节点 $n" "未运行"; fi
done
for t in /camera/image_raw /camera/camera_info /gimbal_to_vision /vision_to_gimbal "/rune/${SIDE}/state"; do
  if has_topic "$t"; then ok "话题 $t" "存在"; else bad "话题 $t" "缺失"; fi
done

# ---------------------------------------------------------------- 任务 2：相机
CAM=$(rate_of /camera/image_raw)
if [[ -n "$CAM" ]]; then
  awk -v v="$CAM" 'BEGIN{ if (v>=15) exit 0; else exit 1 }' \
    && ok "任务2 相机帧率" "${CAM} Hz (>=15)" || bad "任务2 相机帧率" "${CAM} Hz (<15，降分辨率)"
else
  bad "任务2 相机帧率" "无数据"
fi

# ---------------------------------------------------------------- 任务 3：闭环
C_YAW=$(field_1 /vision_to_gimbal yaw); C_PITCH=$(field_1 /vision_to_gimbal pitch)
A_YAW=$(field_1 /gimbal_to_vision yaw); A_PITCH=$(field_1 /gimbal_to_vision pitch)
if [[ -n "$C_YAW" && -n "$A_YAW" ]]; then
  RES=$(awk -v cy="$C_YAW" -v ay="$A_YAW" -v cp="$C_PITCH" -v ap="$A_PITCH" 'BEGIN{
    dy=cy-ay; if(dy<0)dy=-dy; dp=cp-ap; if(dp<0)dp=-dp;
    if (dy<0.02 && dp<0.02) { printf "OK Δyaw=%.3f° Δpitch=%.3f°", dy*57.2958, dp*57.2958; exit 0 }
    printf "NO Δyaw=%.3f° Δpitch=%.3f°", dy*57.2958, dp*57.2958; exit 1 }')
  if [[ "$RES" == OK* ]]; then ok "任务3 云台闭环" "${RES#OK }"; else bad "任务3 云台闭环" "${RES#NO }"; fi
else
  bad "任务3 云台闭环" "取不到指令/实测角"
fi

# ---------------------------------------------------------------- 任务 1：识别准确率
if [[ -n "$ACC_FRAMES" ]]; then
  OUT=$(timeout $((ACC_FRAMES/10 + 40)) ros2 run robomini_vision_cpp accuracy_check \
        --ros-args -p frames:="$ACC_FRAMES" 2>&1 | tail -8)
  echo "$OUT" | grep -q "任务 1 识别验收通过" && ok "任务1 识别准确率" "$(echo "$OUT" | grep -o 'pending 数量一致率: [0-9.]*%')" \
    || bad "任务1 识别准确率" "未达标，详见 accuracy_check 输出"
else
  todo "任务1 识别准确率" "跑 ros2 run robomini_vision_cpp accuracy_check"
fi

# ---------------------------------------------------------------- 任务 4：阶段与分数
ST=$(timeout 3 ros2 topic echo "/rune/${SIDE}/state" --once 2>/dev/null | tr -d '\r')
if [[ -n "$ST" ]]; then
  STAGE=$(echo "$ST" | awk '/^stage:/{print $2}')
  SCORE=$(echo "$ST" | awk '/^score:/{print $2}')
  TG=$(echo "$ST" | awk '/^targets:/{flag=1;next} flag&&/^ *-/{printf "%s ",$2} flag&&/^[a-z_]+:/{flag=0}')
  ok "任务4 裁判状态可读" "stage=$STAGE score=$SCORE targets=[${TG}]"
  [[ "$STAGE" == "3" ]] && ok "任务4 已打到 big 阶段" "stage=3" || todo "任务4 四阶段" "当前 stage=${STAGE:-?}，需跑完 0→3"
else
  bad "任务4 裁判状态" "读不到 /rune/${SIDE}/state"
fi

# ---------------------------------------------------------------- 汇总
echo
printf '%-6s | %-30s | %s\n' "结果" "检查项" "说明"
printf '%s\n' "-------|--------------------------------|-----------------------------"
for r in "${ROWS[@]}"; do echo "$r"; done
echo
echo "自动项：PASS=$PASS FAIL=$FAIL；需人工确认=$MANUAL"
echo
echo "人工项（必须做，验收报告要留证据）："
echo "  □ 任务1 标注画面：debug_view 窗口截图（红框 pending n=4 / 绿框 active n=2）"
echo "  □ 任务2 实时显示：录屏或 record:=true 的 mp4"
echo "  □ 任务4 四阶段：每阶段各截一次 /score 与 /rune/state（stage 0/1/2/3）"
echo "  □ 任务4 命中：/rune/hit 出现 valid: true 的终端截图"
[[ $FAIL -eq 0 ]] && exit 0 || exit 1
