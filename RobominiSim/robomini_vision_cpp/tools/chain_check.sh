#!/usr/bin/env bash
# 链路体检：一次性回答四个问题
#   ① 相机/时钟频率正常吗
#   ② /vision_to_gimbal 的模式分布（mode=1 占比高不高，"偶尔 0"正不正常）
#   ③ 云台是否已跟上下发的角度（闭环有没有收敛）
#   ④ 裁判 stage / 待激活靶 / 分数
#
# 用法：
#   source /opt/ros/jazzy/setup.bash && source ~/robomini_sim/ros2_ws/install/setup.bash
#   bash tools/chain_check.sh [side]        # side 默认 blue
set -uo pipefail
SIDE="${1:-auto}"

# 自动识别哪一侧的仿真在跑
detect_side() {
  if ros2 topic list 2>/dev/null | grep -qx "/rune/blue/state"; then echo blue; return; fi
  if ros2 topic list 2>/dev/null | grep -qx "/rune/red/state"; then echo red; return; fi
  echo blue
}
if [[ "$SIDE" == "auto" ]]; then
  SIDE=$(detect_side)
  echo "（自动识别 side = $SIDE；可显式传入 bash chain_check.sh red）"
fi

# 注意：`ros2 topic echo` **没有** `-n` 参数（只有 --once）。这里用
# "持续 echo + head -n 截断" 来抽样，timeout 兜底防止卡死。
field() {  # topic field count timeout_sec
  timeout "${4:-4}" ros2 topic echo "$1" --field "$2" 2>/dev/null | head -n "$3" | tr -d '\r'
}
rate_of() {
  timeout 6 ros2 topic hz "$1" 2>/dev/null | grep -o 'average rate: [0-9.]*' | tail -1 | awk '{print $3}'
}

SIM_RUNNING=0
ros2 node list 2>/dev/null | grep -qx "/launcher_node" && SIM_RUNNING=1
if [[ $SIM_RUNNING -eq 0 ]]; then
  echo "⚠️  /launcher_node 不在 —— 仿真没在跑（或只起了 gz 没起 ROS 节点）"
  echo "    请在终端 A 执行： cd ~/robomini_sim && source /opt/ros/jazzy/setup.bash \"
  echo "                      && source ros2_ws/install/setup.bash \"
  echo "                      && ros2 launch robomini_sim sim.launch.py"
  echo "    下面的频率/闭环/裁判段落都会是空的，这是预期结果。"
  echo
fi
echo "================ ① 频率 ================"
CAM=$(rate_of /camera/image_raw); CLK=$(rate_of /clock); G2V=$(rate_of /gimbal_to_vision)
echo "  /camera/image_raw : ${CAM:-无数据} Hz   (期望 ~60；低于 15 说明渲染跟不上)"
echo "  /clock            : ${CLK:-无数据} Hz   (Gazebo 每物理步发一次，~1000 Hz 属正常，不是 60)"
echo "  /gimbal_to_vision : ${G2V:-无数据} Hz   (期望 ~100；无数据=launcher_node 没起)"
if [[ -n "$CLK" ]]; then
  awk -v v="$CLK" 'BEGIN{
    if (v < 50) print "  ⚠️ /clock 偏低：仿真可能被暂停，或 step 较大";
    else if (v < 200) print "  ✅ /clock 正常（步长约 " (1000/v) " ms 量级之外，以仿真配置为准）";
    else print "  ✅ /clock 正常（物理步进 ~" (1000/v) " ms，无头仿真常见 ~1000 Hz）";
  }'
fi
if [[ -n "$CAM" ]]; then
  awk -v v="$CAM" 'BEGIN{
    if (v < 15) print "  ⚠️ 相机帧率过低：无头 CPU 渲染 1280x720 常见瓶颈；可试 render_backend:=gpu，或用 gui:=false 的纯无头模式";
    else if (v < 45) print "  ⚠️ 相机帧率偏低但可用（看门狗阈值 0.3 s，仍有余量）";
    else print "  ✅ 相机帧率正常";
  }'
fi

echo "================ ② 指令模式分布 ================"
MODES=$(field /vision_to_gimbal mode 20 5)
if [[ -z "$MODES" ]]; then
  echo "  ❌ 5 秒内没收到 /vision_to_gimbal —— 视觉节点没起？(ros2 node list | grep robomini)"
else
  N0=$(echo "$MODES" | grep -cx 0); N1=$(echo "$MODES" | grep -cx 1); N2=$(echo "$MODES" | grep -cx 2)
  TOTAL=$(echo "$MODES" | grep -c .)
  echo "  采样 $TOTAL 条：mode=0 有 $N0 条, mode=1 有 $N1 条, mode=2 有 $N2 条"
  if [[ "$N1" -gt 0 || "$N2" -gt 0 ]]; then
    echo "  ✅ 有正常指令（mode 0 偶发属于保护动作，看终端 B 的 WARN 日志判断原因）"
  else
    echo "  ❌ 全是 mode=0 —— 目标一直没解出来，看终端 B 日志里的原因"
  fi
fi

echo "================ ③ 闭环：指令 vs 实测 ================"
C_YAW=$(field /vision_to_gimbal yaw 1); C_PITCH=$(field /vision_to_gimbal pitch 1)
A_YAW=$(field /gimbal_to_vision yaw 1); A_PITCH=$(field /gimbal_to_vision pitch 1)
echo "  指令 yaw=${C_YAW:--} pitch=${C_PITCH:--}"
echo "  实测 yaw=${A_YAW:--} pitch=${A_PITCH:--}"
if [[ -n "$C_YAW" && -n "$A_YAW" ]]; then
  awk -v cy="$C_YAW" -v ay="$A_YAW" -v cp="$C_PITCH" -v ap="$A_PITCH" 'BEGIN{
    dy = (cy-ay); if (dy<0) dy=-dy
    dp = (cp-ap); if (dp<0) dp=-dp
    printf "  Δyaw=%.4f rad (%.2f°)  Δpitch=%.4f rad (%.2f°)\n", dy, dy*57.2958, dp, dp*57.2958
    if (dy < 0.02 && dp < 0.02) print "  ✅ 闭环收敛（任务 3 达成）";
    else if (dy < 0.08 && dp < 0.08) print "  ⚠️ 正在收敛/略有滞后（动态靶正常，静止靶应收敛到 <0.02）";
    else print "  ❌ 差得较多：查云台是否响应（TUTORIAL_CPP.md 第 7.4 节的手动 pub 快检）";
  }'
fi

echo "================ ④ 裁判状态 ================"
if ! ros2 topic list 2>/dev/null | grep -qx "/rune/${SIDE}/state"; then
  echo "  ❌ 话题 /rune/${SIDE}/state 不存在 —— 仿真没起，或 side 不是 ${SIDE}"
  STATE=""
elif true; then
  STATE=$(timeout 4 ros2 topic echo "/rune/${SIDE}/state" --once 2>/dev/null | tr -d '\r')
fi
if [[ -z "$STATE" ]]; then
  echo "  ❌ 没收到 /rune/${SIDE}/state（仿真没起来？side 参数对不对？）"
else
  echo "$STATE" | grep -E '^(mode|stage|round|score|control_mode):' | sed 's/^/  /'
  ST=$(echo "$STATE" | awk '/^target_states:/{flag=1; next} flag && /^ *-/{print $2; next} flag && /^[a-z_]+:/{flag=0}' | tr '\n' ' ')
  echo "  target_states = [${ST:- 解析失败}]   (0=off 1=pending 2=active)"
fi
echo
echo "================ ⑤ 节点与关键话题 ================"
NODES=$(ros2 node list 2>/dev/null | grep -Ei 'robomini|launcher|rune|referee|bridge|gz' | sort)
if [[ -z "$NODES" ]]; then
  echo "  ❌ 没有相关节点在跑 —— 仿真/视觉都没起来"
else
  echo "$NODES" | sed 's/^/  /'
  if ! echo "$NODES" | grep -qx "/launcher_node"; then
    echo "  ⚠️ 缺 /launcher_node 与 /rune_referee：仿真没起（终端 A 跑 ros2 launch robomini_sim sim.launch.py）"
  fi
  if ! echo "$NODES" | grep -q "/robomini_auto_aim"; then
    echo "  ⚠️ 缺 /robomini_auto_aim：视觉没起（终端 B 跑 ros2 launch robomini_vision_cpp vision.launch.py）"
  fi
fi
for t in /camera/image_raw /camera/camera_info /gimbal_to_vision /vision_to_gimbal \
         "/rune/${SIDE}/state" "/launcher/${SIDE}/state" "/launcher/${SIDE}/gimbal"; do
  if ros2 topic list 2>/dev/null | grep -qx "$t"; then echo "  ✅ 存在 $t"; else echo "  ❌ 缺少 $t"; fi
done
echo
echo "  ── gz 系统插件（缺它就没有 /rune/*、/launcher/* 逻辑）──"
SO=$(ls "$HOME"/robomini_sim/gz_plugins/install/lib/librobomini*.so 2>/dev/null | head -1)
if [[ -n "$SO" ]]; then
  echo "  ✅ 插件已安装：$SO"
else
  echo "  ❌ 插件未编译安装 —— 这正是 /gimbal_to_vision、/rune/*/state 无数据的根因"
  echo "     修复：sudo apt install -y libgz-sim8-dev libgz-transport13-dev libgz-msgs10-dev libgz-math7-dev libgz-common5-dev"
  echo "            cd ~/robomini_sim && source /opt/ros/jazzy/setup.bash && scripts/build.sh"
fi
echo
echo "提示：mode=0 的原因看终端 B 日志（新版会打印 '指令切到 mode=0：...'）"
