# 三个终端跑起来（终端 A / B / C 各自该敲什么）

> **顺序**：先 A（仿真）→ 再 B（视觉）→ 最后 C（验收/观察）。
> 每个新终端开头都要 source 两行（下面已写全，直接整块复制）。

---

## 终端 A —— 仿真（服务器角色，跑起来就别关）

```bash
# 0) 首次或代码更新后：编 gz 插件 + 编 ROS 包（只需一次）
cd ~/robomini_sim
source /opt/ros/jazzy/setup.bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/build_gz_plugin.sh
colcon build --symlink-install --packages-select robomini_vision_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# 1) 起仿真（日志同时存 /tmp/sim.log，方便事后查）
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py 2>&1 | tee /tmp/sim.log
```

**必须看到这三行**（缺 `[RobominiSim]` 说明插件没加载）：

```
[RobominiSim] Configured world 'robomini' (publish_rate=20 Hz, ...)
[RobominiSim] rune blue: 20 light-bar visuals resolved (5 targets x 4 bars)
[launcher_node] ... fire_rate=3.0/s gimbal_to_vision=100Hz
```

可选参数（按需加在 `sim.launch.py` 后面）：

| 参数 | 用途 |
|---|---|
| `gui:=true` | 打开 Gazebo 窗口（看场面） |
| `side:=red` | 打红方（同时把 yaml 的 `detect.team` 改成 `red`） |
| `fire_speed:=18` | 提高弹速 → 弹道补偿角变小，圆环更居中，丢目标更少 |
| `partition:=你的名字` | **多队同网时必须各设唯一值**，否则互相串台 |

---

## 终端 B —— 视觉（识别 + 对准；确认后再切开火）

```bash
# 每次都先 source（新终端必须）
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash

# 阶段一：只对准不开火（默认为 1，用于验证任务 1/2/3）
ros2 launch robomini_vision_cpp vision.launch.py

# 阶段二：确认识别与对准正常后，Ctrl+C 换成开火（任务 4）
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2

# 阶段三：开火 + 录展示视频
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2 \
  record:=true record_path:=/tmp/demo.mp4

# 附加：抓技术文档配图（窗口里按 s 键）
ros2 launch robomini_vision_cpp vision.launch.py save_snapshot_dir:=/tmp/evidence

# 远程/无显示器时（只看录像）
ros2 launch robomini_vision_cpp vision.launch.py headless:=true record:=true record_path:=/tmp/a.mp4
```

**期望日志**：

```
[robomini_auto_aim] 相机帧率 30.1 Hz                  ← 每 5 秒一条
[robomini_auto_aim] 指令切到 mode=0：未找到待激活靶     ← 短暂
（约 1 秒后云台自己左右扫 = 搜索中，随后锁定）
```

**HUD 上要看到**：`cmd mode=1 locked=True` + 红框 `pending n=4` + 绿框 `active n=2`。

---

## 终端 C —— 验收与观察（临时命令都在这里敲）

```bash
# 每次先 source
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
```

### C-1 基础体检（30 秒，判断"能不能开工"）

```bash
# 一键：节点 + 话题 + 频率 + 闭环 + 裁判状态
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/chain_check.sh

# 或分开看
ros2 node list | sort                                    # 应有 5 个节点
ros2 topic hz /camera/image_raw                          # 应 ≥15 Hz
ros2 topic hz /gimbal_to_vision                          # 应 ~100 Hz
ros2 topic echo /rune/state --once | grep -E "stage|targets|score"
```

### C-2 任务 1 识别验收

```bash
# 量化：跑 200 帧，比对识别计数 vs 裁判真值，一致率应 ≥90%
ros2 run robomini_vision_cpp accuracy_check --ros-args -p frames:=200

# 单帧诊断（为什么没认出某个靶）
ros2 run robomini_vision_cpp detect_probe
ros2 run robomini_vision_cpp detect_probe --ros-args -p save_dir:=/tmp/probe   # 存原图+掩膜
```

### C-3 任务 3 位姿/转角验收

```bash
# 闭环偏差（Δ<0.02 rad 即通过）
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/chain_check.sh

# 手动指定云台角度，验证链路（绕过视觉）
ros2 topic pub --once /vision_to_gimbal robomini_interfaces/msg/VisionToGimbal \
  "{mode: 1, yaw: 0.0, pitch: 0.2, yaw_vel: 0.0, yaw_acc: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}"

# 离线自检（不需要仿真）：数学一致性 + 合成图端到端
ros2 run robomini_vision_cpp parity_dump > /tmp/p.txt && \
  python3 ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/compare_parity.py \
          ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/PARITY_EXPECTED.txt /tmp/p.txt
ros2 run robomini_vision_cpp synth_verify
ros2 run robomini_vision_cpp pnp_probe
```

### C-4 任务 4 击打验收（终端 B 已开火）

```bash
ros2 topic echo /rune/hit --once                 # 期望 valid: true
ros2 topic echo /score --once                    # 每命中递增；fixed 阶段共 150
ros2 topic echo /rune/state --once               # 看 stage 0→1→2→3

# 切模式（调试/加速）
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: fixed, a: 0.0, omega: 0.0}"
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: big, a: 0.0, omega: 0.0}"
ros2 service call /rune/next_stage std_srvs/srv/Trigger "{}"
ros2 service call /rune/reset std_srvs/srv/Trigger "{}"
ros2 service call /sim/reset std_srvs/srv/Trigger "{}"

# 旋转阶段确认前馈在发（应非 0）
timeout 3 ros2 topic echo /vision_to_gimbal --field yaw_vel | head -5
```

### C-5 一键总验收

```bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/acceptance_test.sh blue --accuracy 60
```

### C-6 连续盯状态（跑四阶段时用）

```bash
# 每 2 秒打印一次 stage/score
while true; do ros2 topic echo /rune/state --once 2>/dev/null | grep -E "^(stage|score):" | tr '\n' ' '; echo; sleep 2; done
```

---

## 常见临时命令速查

```bash
# 相机分辨率（帧率低时降到 640x360；--restore 可恢复）
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/lower_camera_res.sh

# 抓日志发给队友排查
ros2 launch robomini_vision_cpp vision.launch.py 2>&1 | tee /tmp/vision.log
grep -iE "error|fail|warn" /tmp/vision.log

# 干净重启（不改代码）
pkill -f robomini_auto_aim; pkill -f robomini_debug_view
```

---

## 一屏速记

| 终端 | 一句话职责 | 核心命令 |
|---|---|---|
| **A** | 仿真服务器 | `ros2 launch robomini_sim sim.launch.py` |
| **B** | 视觉（先对准后开火） | `ros2 launch robomini_vision_cpp vision.launch.py [control_mode:=2]` |
| **C** | 验收/观察/调服务 | `chain_check.sh`、`accuracy_check`、`/rune/hit`、`/score` |
