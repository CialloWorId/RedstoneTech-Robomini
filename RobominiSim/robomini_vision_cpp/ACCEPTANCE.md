# 验收流程：证明四个考核任务全部完成

> 这份文档是**可执行的验收清单**：每一项都写明「跑什么 → 期望什么 → 判定阈值 → 留什么证据」。
> 全部做完，就是一个可以直接放进提交材料、也能当众复现的验收报告。
>
> 适用前提：仿真（`sim.launch.py`）与视觉（`vision.launch.py`）都在运行。

---

## 0. 一分钟总览：自动验收

```bash
# 仿真在终端 A 跑着、视觉在终端 B 跑着，另开终端 C：
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/acceptance_test.sh
```

它会输出一张汇总表，覆盖：gz 插件、5 个节点、5 个话题、相机帧率、云台闭环、裁判状态。
加上 `--accuracy 60` 还会跑 60 帧识别准确率：

```bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/acceptance_test.sh blue --accuracy 60
```

自动项全 PASS 只是"基础没塌"，**四个任务各自的验收要按下面逐项做**（有些必须人工留证据）。

---

## 任务 1（10 分）：识别"待激活/已激活"两种灯效并标注

### 1.1 量化验收：识别准确率 ≥ 90%

```bash
ros2 run robomini_vision_cpp accuracy_check --ros-args -p frames:=200
```

它把**我们识别的灯态计数**与**裁判真值**逐帧比对（这是唯一用到 `/rune/state` 的场合，
仅作验收工具，不进判决路径）。

**通过标准**：

```
=== 总结（200 帧，stage=0）===
  pending 数量一致率: 98.5%（197/200）
  active  数量一致率: 97.0%（194/200）

✅ 任务 1 识别验收通过（两项均 >= 90%）
```

| 现象 | 含义 | 处置 |
|---|---|---|
| pending 一致率低 | 最高/最低位置的靶漏检 | 前面讲的丢目标搜索 + `search.pitch` 调整 |
| active 一致率低 | 灯条粘连 / off 靶误检 | `detect.min_area` 降、`cluster_scale` 微调 |
| 一致率 100% 但画面框错位 | 极少见 | 用 `detect_probe` 看单帧 blob 明细 |

### 1.2 人工验收：标注画面

```bash
ros2 launch robomini_vision_cpp vision.launch.py save_snapshot_dir:=/tmp/evidence
# 在窗口里按 s 键，图存到 /tmp/evidence/
```

**必须看到**（这是评分的直接证据）：

- 待激活靶：**红色框 + 红色十字 + 标签 `pending n=4`** —— 全画面**有且仅有一个**
- 已激活靶：**绿色框 + 标签 `active n=2`**
- 未激活靶：**没有框**（灯灭，不误检）

**留证据**：抓 2~3 张，覆盖"靶在上方"和"靶在下方"两种情况（说明全环都能识别）。

---

## 任务 2（10 分）：调用相机并实时显示

### 2.1 自动验收：帧率与话题

```bash
ros2 topic hz /camera/image_raw          # 期望 ≥ 15 Hz（640×360 下实测 23~34 Hz）
ros2 topic echo /camera/camera_info --once | head -12   # k: [fx 0 cx ...] 应为真实内参
```

### 2.2 人工验收：实时画面

```bash
ros2 launch robomini_vision_cpp vision.launch.py
```

`robomini vision` 窗口里必须是**实时刷新的相机画面**（HUD 的 FPS 在跳动），
并且叠加了任务 1 的标注。

**留证据**：`record:=true record_path:=/tmp/task2_display.mp4` 录 10 秒；
或用系统录屏同时录下"窗口在动 + HUD 帧率"。

---

## 任务 3（10 分）：解算待激活靶位姿 + 计算枪管转角

### 3.1 自动验收：闭环收敛

```bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/chain_check.sh
```

**通过标准**（第 ③ 段）：

```
指令 yaw=-0.1181 pitch=0.3173 / 实测 yaw=-0.1190 pitch=0.3168
Δyaw=0.0009 rad (0.05°)  Δpitch=0.0005 rad (0.03°)
✅ 闭环收敛（任务 3 达成）
```

阈值：**Δyaw、Δpitch 均 < 0.02 rad（约 1.1°）**。
（`fixed` 阶段靶静止，必须收敛到这个量级；`small/big` 阶段有动态滞后，Δ 会大一些，属正常。）

### 3.2 位姿正确性：PnP 重投影误差

```bash
ros2 run robomini_vision_cpp detect_probe
```

**通过标准**：

```
    靶板: pending  灯条=4  中心=(xxx,xxx)  面积=xxx  共圆rtol=0.0xx
    ✅ pending 靶 PnP 成功: 距离 x.xxx m, 重投影 0.0xx px
```

阈值：**重投影误差 < 1 px**（本包实测 0.03~0.09 px）。

> 距离（深度）精度约 1~3 cm 属物理上限（基线仅 9.5 cm，`dz/dpx = z²/(f·a) ≈ 0.17 m/px`），
> 不影响瞄准：角度误差 0.01° 级、按解算角度发射脱靶 2 mm 级（见 `synth_verify`）。

### 3.3 人工验收：云台跟随

HUD 上 `cmd mode=1 locked=True`，且画面里红十字稳定压在待激活靶中心（不是边缘）。
**留证据**：录屏 10 秒，包含 `/vision_to_gimbal` 与 `/gimbal_to_vision` 两个 echo 的数值对比。

---

## 任务 4（40 分）：部署到仿真，击打各阶段能量机关

四个阶段：`0 fixed → 1 random_fixed → 2 small → 3 big`，每阶段依次命中 5 个不同靶。

### 4.1 阶段 0（fixed）：开火校准

```bash
# 终端 B
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2
# 终端 C
ros2 topic echo /rune/hit --once      # 期望 valid: true
ros2 topic echo /score --once         # 每命中 +30，5 靶共 150
```

**通过标准**：`valid: true` 且 `score` 从 0 涨到 150，`stage` 变 1。

### 4.2 阶段 1（random_fixed）

自动进入（`auto_advance:=true`）。多了一件事：**未命中 3 s 会换靶**，考验响应速度。

```bash
ros2 topic echo /rune/state --once    # stage: 1
```

**通过标准**：score 继续 +40/发（random_fixed 自主档），5 靶后 `stage` 变 2。

### 4.3 阶段 2/3（small / big）：旋转靶

```bash
# 也可以直接跳到大能量机关调试
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: big, a: 0.0, omega: 0.0}"
```

**这一步的验收重点是"速度前馈在工作"**：

```bash
timeout 3 ros2 topic echo /vision_to_gimbal --field yaw_vel | head -5    # 应非 0（±0.2~0.5 rad/s）
ros2 topic echo /score --once                                            # 每命中 +50~60
```

**通过标准**：`stage` 走到 3 且 `/score` 在 small/big 阶段继续增长。

打不中时按顺序调（见 `TUTORIAL_CPP.md` §9.3）：
`solve.latency_s`（0.09→0.11→0.13）→ `solve.max_rate`（8→4）→ `fire_shots`（1→2）。

### 4.4 四阶段一次性跑完（最终验收）

```bash
# 终端 B：开火 + 录像（这就是"展示视频"的素材）
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2 \
  record:=true record_path:=/tmp/task4_full_run.mp4

# 终端 C：每 2 秒看一次状态，记录 stage 变化
while true; do
  ros2 topic echo /rune/state --once 2>/dev/null | grep -E "^(stage|score):" | tr '\n' ' '
  echo
  sleep 2
done
```

**验收表**（照这个记录，就是提交材料里的结果表）：

| 阶段 | 期望 | 实测（自填） | 证据 |
|---|---|---|---|
| 0 fixed | 5 靶全中，score 150 | | `/score` 截图 |
| 1 random_fixed | 5 靶全中，score +200 | | `/rune/state` stage=1 |
| 2 small | 5 靶全中，score 递增 | | 旋转靶录像段 |
| 3 big | 5 靶全中，score 递增 | | `/rune/hit` valid=true |

---

## 5. 提交材料证据清单

| 材料 | 怎么产出 | 验收要求 |
|---|---|---|
| **展示视频** | `record:=true record_path:=/tmp/demo.mp4` | ≥60 s，含"识别标注 + 云台跟随 + 命中计分"三段；最好覆盖 fixed 与 big 各一阶段 |
| **技术文档配图** | 窗口按 `s`（`save_snapshot_dir`） | ① 五靶全框+一个红色 pending；② HUD 放大（PnP dist/reproj/aim）；③ 旋转靶一帧；④ `valid: true` 终端截图 |
| **识别准确率** | `accuracy_check` | 贴总结两行（pending/active 一致率） |
| **闭环精度** | `chain_check.sh` ③ 段 | 贴 Δ 那一行 |
| **四阶段结果** | `/score` + `stage` | 填第 4.4 节的表 |
| **代码仓库** | `git init` + 推送 | README 里写清构建与运行步骤 |

---

## 6. 常见"验收不通过"对照表

| 自动项 | 不通过时先看 |
|---|---|
| 节点缺失 | 终端 A/B 是否都起来了（`ros2 node list`） |
| 相机帧率 < 15 | `tools/lower_camera_res.sh` 降到 640×360；或 `render_backend:=gpu` |
| 任务3 闭环 Δ > 0.02 | 先用 §TUTORIAL 7.4 的手动 pub 区分"视觉没发"还是"仿真没接" |
| 任务1 一致率 < 90% | `detect_probe` 看单帧 blob/簇/拒绝原因 |
| 读不到 `/rune/*/state` | gz 插件是否编译安装（`build_gz_plugin.sh`） |
| `valid: false` | `ammo_mode:=counting` 超发扣分 → 改 `unlimited` 或 `fire_shots: 1` |

---

## 7. 一页纸验收流程（打印版）

```
□ ① 环境：build_gz_plugin.sh 已跑，.so 存在；5 个节点在跑；5 个话题存在
□ ② 任务2：ros2 topic hz /camera/image_raw  ≥15 Hz
□ ③ 任务1：accuracy_check → 两项一致率 ≥90%；截图含红框 pending n=4
□ ④ 任务3：chain_check ③ 段 Δ<0.02 rad；detect_probe 显示 PnP 成功、reproj<1px
□ ⑤ 任务4 stage0：valid: true，score→150，stage→1
□ ⑥ 任务4 stage1：score 继续增长，stage→2
□ ⑦ 任务4 stage2/3：yaw_vel 非 0，score 继续增长，stage→3
□ ⑧ 材料：demo.mp4 + 4 张配图 + 结果表 + 仓库地址
□ ⑨ 反绕题自查：grep RuneState 只在 accuracy_check / calib_recorder / detect_probe 里
```
