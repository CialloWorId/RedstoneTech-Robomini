#!/usr/bin/env bash
# 任务 3 证据采集：位姿解算 + 枪管转角解算，全部落到 home 下。
#
# 产出（默认 ~/rune_evidence/）：
#   task3_chain_check.txt    闭环偏差（指令角 vs 云台实测角，Δ<0.02 rad 为通过）
#   task3_detect_probe.txt   实机 PnP：4 灯条 → 位姿（距离/重投影误差）
#   task3_synth_verify.txt   合成图端到端自测（14 项断言，无需仿真）
#   task3_parity.txt         跨语言等值校验（10 项数值与已验证实现逐位一致）
#   task3_pnp_probe.txt      PnP 探针：送进去的 4 个点、各策略尝试、解出的角度与脱靶量
#   task3_summary.md         自动汇总的小结表（可直接放进技术文档）
#
# 用法：
#   bash tools/record_task3.sh            # 仿真+视觉在跑时采集实机项；离线项总是采集
#   OUT_DIR=~/rune_evidence bash tools/record_task3.sh
set -uo pipefail
OUT="${OUT_DIR:-$HOME/rune_evidence}"
mkdir -p "$OUT"
STAMP="$(date +%Y%m%d_%H%M%S)"
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=== 任务 3 证据 → $OUT ==="

SIM_OK=0
ros2 topic list 2>/dev/null | grep -qx /camera/image_raw && SIM_OK=1

# ---------------------------------------------------------------- 1) 离线项（不需要仿真）
echo "[1/4] 合成图端到端自测 synth_verify ..."
timeout 60 ros2 run robomini_vision_cpp synth_verify > "$OUT/task3_synth_verify.txt" 2>&1 || true
SYNTH_LINE=$(grep -E "全部通过|项未通过" "$OUT/task3_synth_verify.txt" | tail -1)
echo "    ${SYNTH_LINE:-（无输出）}"

echo "[2/4] PnP 探针 pnp_probe ..."
timeout 60 ros2 run robomini_vision_cpp pnp_probe > "$OUT/task3_pnp_probe.txt" 2>&1 || true
PROBE_LINE=$(grep -E "✅ 成功|❌ 失败" "$OUT/task3_pnp_probe.txt" | head -1)
PROBE_MISS=$(grep -E "最近点偏差" "$OUT/task3_pnp_probe.txt" | head -1)
echo "    ${PROBE_LINE:-（无输出）}"
echo "    ${PROBE_MISS:-}"

echo "[3/4] 跨语言等值校验 parity_dump ..."
ros2 run robomini_vision_cpp parity_dump > "$OUT/task3_parity_raw.txt" 2>/dev/null || true
if [[ -f "$OUT/task3_parity_raw.txt" ]]; then
  python3 "$PKG/tools/compare_parity.py" "$PKG/tools/PARITY_EXPECTED.txt" \
    "$OUT/task3_parity_raw.txt" > "$OUT/task3_parity.txt" 2>&1 || true
  PARITY_LINE=$(grep -E "✅|❌" "$OUT/task3_parity.txt" | tail -1)
  echo "    ${PARITY_LINE:-（无输出）}"
fi

# ---------------------------------------------------------------- 2) 实机项
CHAIN_LINE="（未采集：仿真/视觉未运行）"
PNP_LINE="（未采集）"
if [[ $SIM_OK -eq 1 ]]; then
  echo "[4/4] 实机：闭环偏差 + 实机 PnP ..."
  timeout 30 bash "$PKG/tools/chain_check.sh" > "$OUT/task3_chain_check.txt" 2>&1 || true
  CHAIN_LINE=$(grep -E "Δyaw=" "$OUT/task3_chain_check.txt" | head -1)
  grep -E "闭环收敛|正在收敛|差得较多" "$OUT/task3_chain_check.txt" | head -1 | sed 's/^/    /'

  timeout 10 ros2 run robomini_vision_cpp detect_probe --ros-args -p rate_hz:=1.0 \
    > "$OUT/task3_detect_probe.txt" 2>&1 || true
  PNP_LINE=$(grep -E "PnP 成功|PnP 失败" "$OUT/task3_detect_probe.txt" | head -1)
  [[ -z "$PNP_LINE" ]] && PNP_LINE=$(grep -E "没有 pending 靶" "$OUT/task3_detect_probe.txt" | head -1)
  echo "    ${PNP_LINE:-（无输出）}"
else
  echo "    ⚠️ 仿真未运行，跳过实机项（只保留离线证据）"
fi

# ---------------------------------------------------------------- 3) 汇总
cat > "$OUT/task3_summary.md" <<EOF2
# 任务 3 验收小结（$STAMP）
## 分数构成
- 解算待激活靶位姿（10 分的上半）
- 计算枪管由当前朝向瞄准目标所需转角（10 分的下半）

## 一、离线可复现证明（不依赖仿真，评委可自行跑）
| 检查 | 命令 | 结果 |
|---|---|---|
| 合成图端到端 14 项断言 | \`ros2 run robomini_vision_cpp synth_verify\` | ${SYNTH_LINE:-未采集} |
| PnP 探针（4 灯条→位姿） | \`ros2 run robomini_vision_cpp pnp_probe\` | ${PROBE_LINE:-未采集} |
| 按解算角度发射的脱靶量 | 同上 | ${PROBE_MISS:-未采集} |
| 数学与已验证实现逐位一致（10 项） | \`parity_dump\` + \`compare_parity.py\` | ${PARITY_LINE:-未采集} |

## 二、实机（仿真）证明
| 检查 | 判据 | 实测 |
|---|---|---|
| 云台闭环偏差 | Δyaw、Δpitch 均 < 0.02 rad（≈1.1°） | ${CHAIN_LINE:-未采集} |
| 实机 PnP 位姿 | 重投影误差 < 1 px | ${PNP_LINE:-未采集} |

## 三、原理摘要（技术文档用）
1. 位姿：4 根灯条中心在靶板系精确已知（距靶心 ±0.0475 m，构成边长 0.095 m 的正方形），
   用 \`cv::solvePnP(SOLVEPNP_IPPE)\` + \`solvePnPRefineLM\` 得到 R、t；
   该构型对 90° 循环置换对称，检测端按极角排序即可，无需区分哪根是哪根。
2. 转角：\`p_pitch = [[1,0,0],[0,0,1],[0,-1,0]]·p_cv + (0,0.036,0.075)\`
   （相机光轴 → 枪管 +Y）；再解
   \`yaw* = atan2(-(px-mx), (py-my))\`、\`pitch* = ballistic(d,h,v)\`，
   枪口 0.095 m 偏移用 4 次不动点迭代消掉，弹道含重力补偿（可选阻力）。
3. 深度精度上限：\`dz/dpx = z²/(f·a)\`，3 m 处 ≈0.17 m/px ⇒ 深度 1~3 cm 偏差属几何必然，
   但角度误差仅 0.01°，按解算角发射脱靶 2 mm 级。

## 四、采集到的文件
$(ls -1 "$OUT"/task3_* 2>/dev/null | xargs -n1 basename | sed 's/^/- /')
EOF2

echo
echo "=== 结果 ==="
ls -1 "$OUT"/task3_* 2>/dev/null | sed 's/^/  /'
echo
echo "小结已生成： $OUT/task3_summary.md"
echo "打包提交：   tar -czf ~/task3_evidence.tar.gz -C $(dirname "$OUT") $(basename "$OUT")"
