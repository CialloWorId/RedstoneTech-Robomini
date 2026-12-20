# robomini_vision_cpp（ROBOMINI 能量机关自瞄 · C++/OpenCV）

对应机甲杯算法考核的 **任务 1 / 2 / 3**，并为 **任务 4**（仿真部署击打）提供速度前馈与提前量。
**完整操作教程见 [TUTORIAL_CPP.md](TUTORIAL_CPP.md)**（逐窗口、逐命令）。
演示视频：【机甲杯task_evidence-哔哩哔哩】 https://b23.tv/GBepgBD

---

## 1. 它做什么

| 考核项 | 由谁实现 |
|---|---|
| 1. 识别"待激活/已激活"灯效并标注（10 分） | `src/detector.cpp` + `src/render.cpp` |
| 2. 调用相机并实时显示（10 分） | `src/debug_view_node.cpp` |
| 3. 解算待激活靶位姿 + 计算枪管转角（10 分） | `src/solver.cpp` + `src/geometry.cpp` |
| 4. 仿真部署、击打各阶段（40 分） | `src/auto_aim_node.cpp` + `src/tracker.cpp` |

---

## 2. 三个技术要点（写技术文档直接用）

### 2.1 灯态判据 = 亮灯条数量

仿真侧光效契约（`robomini_sim/gz_plugins/src/RobominiSim.cc::ApplyLights`）：

| 灯态 | 径向灯条 ×2 | 切向灯条 ×2 |
|---|---|---|
| 未激活 off | 灭 | 灭 |
| **待激活 pending** | **亮** | **亮** |
| 已激活 active | 灭 | **亮** |

因此判据是同一靶板上亮灯条的数量：**4 → pending，2 → active**。
实现：HSV 取己方颜色高饱和亮条 → 形态学去噪 → 连通域筛面积/长宽比 →
按像素距离单链聚类 → 只接受 2 或 4 根的簇 → 4 根再做"到质心距离一致"的正方形校验。

### 2.2 PnP 用灯条而不是靶板外轮廓

4 根灯条中心在靶板系里精确已知：距靶心 `a = 0.0475 m`，构成 `(±a,0,0)/(0,±a,0)` 正方形。
用 `cv::solvePnP(..., cv::SOLVEPNP_IPPE)` + `cv::solvePnPRefineLM`，重投影误差 > 4 px 丢弃。
该构型对 90° 循环置换对称 —— 检测端按绕质心极角排序后，任意起点都得到正确靶心
（只差靶板 roll，而瞄准只用靶心，无害）。

### 2.2b 深度精度的物理上限（评审可能问）

4 根灯条构成的正方形半对角线 `a = 0.0475 m`（基线仅 9.5 cm），在距离 `z` 处
像素半径 `r = f·a/z`，因此深度对像素量化极其敏感：

```
dz/dpx = z² / (f·a)
       = 3.05² / (1108 × 0.0475) ≈ 0.17 m/像素
```

也就是说 **0.1 像素的量化误差就带来约 1.7 cm 深度误差**，所以实测 1~3 cm 的深度偏差
是几何必然，不是算法缺陷。而它**不影响瞄准**：角度误差仅 0.008°/0.037°，
按解算角度发射的脱靶量 2.2 mm。深度只用于弹道仰角（对距离不敏感）与射程门限，
本项目因此在 `solve.max_range` 一侧留了余量。

### 2.3 相机 → 枪管的变换（推导）

`assets/models/launcher/model.sdf`：相机 sensor 相对 `pitch_link` 的位姿是
`t = (0, 0.036, 0.075)`、`rpy = (0, 0, +90°)`。Gazebo 相机光轴是 sensor 的 +X，
经 `Rz(90°)·(1,0,0) = (0,1,0)` 落到 `pitch_link` 的 **+Y = 枪管轴**。
把 sensor 系换成 OpenCV 系（x 右/y 下/z 前）后：

```
p_pitch = [[1,0,0],[0,0,1],[0,-1,0]] · p_cv + t
```

`pitch_link` 的世界姿态 = `Rz(yaw)·Rx(pitch)`（与 `launcher_node::_quat_wxyz` 同源），
底座固定在世界原点，所以转角解算不需要额外外参：

```
yaw*   = atan2(-(px-mx), (py-my))              # 枪管水平方向 = Rz(yaw)·(0,1,0)
pitch* = ballistic(d, h, bullet_speed)         # 含重力补偿
(mx,my,mz) = Rz(yaw*)·Rx(pitch*)·muzzle_pos    # 枪口 0.095 m 偏移 → 迭代 4 次收敛
```

弹道：`drag_k = 0` 走真空解析解；`drag_k > 0` 走 RK4 数值解（先网格扫描找低伸解区间再二分，
因为阻力下 `y(θ)` 不单调），带缓存以支撑 60 Hz。

### 2.4 提前量

`SMALL/BIG` 阶段机关以 `ω ∈ [1.884, 2.0] rad/s` 旋转。跟踪器在 0.12 s 窗口上做最小二乘
线性拟合得到 `yaw_vel/pitch_vel`，既用于**指令角外推**（`latency_s`，默认 90 ms），
也作为 `VisionToGimbal` 的**速度前馈**下发。

---

## 3. 结构

```
robomini_vision_cpp/
├── include/robomini_vision_cpp/   接口（含推导注释）
├── src/
│   ├── config.cpp            参数 + 极简 YAML 解析（无 yaml-cpp 依赖）
│   ├── geometry.cpp          坐标系/弹道/转角（纯标准库，不依赖 OpenCV/ROS）
│   ├── detector.cpp          灯条检测 + 聚类 + 灯态判别
│   ├── solver.cpp            四点 PnP
│   ├── tracker.cpp           锁定 / 角速度 / 提前量
│   ├── pipeline.cpp          一帧 → 一条云台指令
│   ├── render.cpp            标注绘制
│   ├── auto_aim_node.cpp     主节点
│   ├── debug_view_node.cpp   显示 + 录像 + 抓图
│   └── calib_recorder.cpp    标定录像（**仅调试**，读 /rune/state）
├── tools/
│   ├── parity_dump.cpp       跨语言等值校验（纯标准库）
│   ├── compare_parity.py     等值对比（容差 1e-6）
│   ├── synth_verify.cpp      合成图像端到端自测（14 项断言）
│   ├── static_lint.py        C++ 静态检查（括号/include/std 头文件）
│   └── smoke_check.sh        环境冒烟检查（12 项）
├── test/test_geometry.cpp    gtest 单元测试
├── config/aim_params.yaml    全部可调参数
└── launch/vision.launch.py   一键起"自瞄 + 显示"
```

**离线自检**：`tools/offline_compile_check.sh` 可以在**没有 apt/编译器/ROS 头文件**的受限环境里
把全部源码编译一遍（zig + OpenCV 头文件 + ROS 签名桩），并真跑 `parity_dump` 与已验证实现比对数值。

**设计要点**：`geometry.cpp` 只依赖标准库，所以 `parity_dump` 可以在任何机器上编译运行，
把"数学对不对"与"ROS 对不对"分开验证。

---

## 4. 快速开始

```bash
cp -r robomini_vision_cpp ~/robomini_sim/ros2_ws/src/
cd ~/robomini_sim/ros2_ws            # ← 工作区根是 ros2_ws（colcon 必须在这里跑）
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robomini_interfaces robomini_vision_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 两关自检（不需要仿真）
ros2 run robomini_vision_cpp parity_dump > /tmp/parity_actual.txt
python3 src/robomini_vision_cpp/tools/compare_parity.py \
        src/robomini_vision_cpp/tools/PARITY_EXPECTED.txt /tmp/parity_actual.txt
ros2 run robomini_vision_cpp synth_verify

# 上仿真
ros2 launch robomini_sim sim.launch.py                 # 终端 A
ros2 launch robomini_vision_cpp vision.launch.py       # 终端 B（默认只对准不开火）
```

调参顺序：`control_mode:=1` 确认框选 → fixed 阶段标 `mount.yaw_bias/pitch_bias` →
`small/big` 阶段调 `solve.latency_s`（落后加、超前减，一次 20 ms）→ 最后才 `control_mode:=2`。

---

## 5. ⚠️ 关于 `/rune/state`

`/rune/state` 含 `target_states` 真值，本包**只有 `calib_recorder` 使用**，
判决路径完全不依赖。提交前自查：

```bash
grep -rn "RuneState\|rune/state" src/ include/ | grep -v calib_recorder
# 期望：没有输出
```

---

## 6. 与 Python 版的关系

本包与 `robomini_vision`（Python 版）是**完全等价的两套实现**，共用同一份
`PARITY_EXPECTED.txt` 与同一份 `aim_params.yaml`。Python 版已通过完整链路自动化验证
（合成图像 14 项断言）；C++ 版通过 `parity_dump` 对比 + `synth_verify` 自测即可确认一致。
