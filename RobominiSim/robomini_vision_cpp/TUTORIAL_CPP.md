# ROBOMINI 能量机关自瞄 · **C++ / OpenCV** 版完整教程

> 面向第一次上手的队友。**每一步都写了「在哪个窗口、敲什么、应该看到什么、没看到怎么办」。**
> 顺序照做即可完成考核任务 1/2/3（当天出结果）与任务 4（跑完四个阶段）。
>
> 预计：环境 20 min ｜ 编译 10 min ｜ 两道自检 5 min ｜ 只看不打 10 min ｜ 对准 15 min ｜ 校准 20 min ｜ 四阶段 30 min

**重要前提**：本包的数学部分与一份**已在本机跑过全链路验证的 Python 实现**逐公式对应，
因此教程第 4 节安排了两道**不需要仿真**的自检（跨语言等值校验 + 合成图像端到端自测）。
**先把这两关跑绿，再上仿真**——这样能避免 90% 的"到底是代码错还是环境错"。

---

## 目录

- [0. 三块屏幕怎么分](#0-三块屏幕怎么分)
- [1. 环境准备（终端 A）](#1-环境准备终端-a)
- [2. 代码放置（终端 A）](#2-代码放置终端-a)
- [3. 编译（终端 A）](#3-编译终端-a)
- [4. 两道自检：不启动仿真先证明算法对](#4-两道自检不启动仿真先证明算法对)
- [5. 启动仿真 + 冒烟检查](#5-启动仿真--冒烟检查)
- [6. 任务 1 + 任务 2：只看不打（终端 B）](#6-任务-1--任务-2只看不打终端-b)
- [7. 任务 3：只对准不开火（终端 B）](#7-任务-3只对准不开火终端-b)
- [8. 打点校准（固定靶阶段）](#8-打点校准固定靶阶段)
- [9. 任务 4：开火并跑完四个阶段](#9-任务-4开火并跑完四个阶段)
- [10. 出提交材料（视频 / 图 / 文档）](#10-出提交材料视频--图--文档)
- [11. 参数速查表](#11-参数速查表)
- [12. 排障表](#12-排障表)
- [13. Git 提交](#13-git-提交)
- [14. 代码导读：哪个文件对应哪道题](#14-代码导读哪个文件对应哪道题)
- [15. 一页纸检查清单](#15-一页纸检查清单)

---

## 0. 三块屏幕怎么分

按 `Ctrl + Alt + T` 开第一个终端，再按两次得到三个窗口（或 VS Code 里开三个终端 tab）。

| 窗口 | 用途 | 常驻命令 |
|---|---|---|
| **终端 A** | 跑仿真（Gazebo）+ 编译 | `ros2 launch robomini_sim sim.launch.py` |
| **终端 B** | 跑视觉（自瞄 + 显示） | `ros2 launch robomini_vision_cpp vision.launch.py` |
| **终端 C** | 查话题 / 调服务 / 排障 | 临时命令 |

> 每个新终端都要 source 两行环境（第 3.5 节会给可以写进 `~/.bashrc` 的版本）。
> 忘了 source 的典型症状：`Package 'robomini_vision_cpp' not found`。

---

## 1. 环境准备（终端 A）

### 1.1 检查系统

```bash
lsb_release -a          # 期望 Ubuntu 24.04
ls /opt/ros             # 期望有 jazzy
gz --versions           # 期望 8.x.x（Gazebo Harmonic）
```

### 1.2 一次装齐依赖（C++ 版需要这些）

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  libopencv-dev \
  python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim
```

> 没有 ROS 2 Jazzy 就先按官方文档装（Ubuntu 24.04 用 deb 包最省事）：
> ```bash
> sudo apt install -y software-properties-common
> sudo add-apt-repository universe
> # 按 https://docs.ros.org/en/jazzy/Installation.html 添加 GPG 源后：
> sudo apt install -y ros-jazzy-desktop
> ```

### 1.3 验证 C++ 工具链与 OpenCV

```bash
g++ --version | head -1                 # 期望 g++ (Ubuntu 13.x ...)
cmake --version | head -1               # 期望 cmake version 3.28+
pkg-config --modversion opencv4         # 期望 4.x.x（说明 libopencv-dev 装好了）
```

**任一条失败**：

| 缺什么 | 症状 | 处置 |
|---|---|---|
| `g++` | `command not found` | `sudo apt install build-essential` |
| `cmake` | `command not found` | `sudo apt install cmake` |
| `opencv4` | `pkg-config: ... not found` | `sudo apt install libopencv-dev` |

---

## 2. 代码放置（终端 A）

### 2.1 确认仿真本体在工作区

```bash
cd ~/robomini_sim && ls ros2_ws/src
```

期望看到：

```
robomini_interfaces   robomini_sim   robomini_vision_cpp
```

如果没有 `robomini_vision_cpp`，拷进去（路径按你实际拿到的位置改）：

```bash
cp -r <你拿到 robomini_vision_cpp 的路径> ~/robomini_sim/ros2_ws/src/
```

> 从我这台机器的 snap 目录拷（如果它还在）：
> ```bash
> cp -r /home/xch/snap/dsh-desktop-community/2/dsh_workspace/robomini_vision_cpp \
>       ~/robomini_sim/ros2_ws/src/
> ```

### 2.2 看一眼代码结构（可选，但建议）

```bash
cd ~/robomini_sim/ros2_ws/src/robomini_vision_cpp
find . -type f | sort
```

应看到 `CMakeLists.txt`、`package.xml`、`include/`、`src/`、`config/`、`launch/`、`tools/`、`test/`。

---

## 3. 编译（终端 A）

### 3.1 编译

> ⚠️ **工作区根是 `~/robomini_sim/ros2_ws`。** 仓库根 `~/robomini_sim` 里没有 `build/`——
> 在那里跑 colcon 会另起一套构建目录，之后 `colcon test` 就会报
> `Has this package been built before?`。**`build` / `install` / `log` 都应落在 `ros2_ws/` 下。**

```bash
cd ~/robomini_sim/ros2_ws                   # ← 注意是 ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --packages-select robomini_interfaces robomini_vision_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash                   # 编译完必须 source，且每个新终端都要 source
```

> `--symlink-install` 让 `config/aim_params.yaml` 变成软链接：**以后改参数不用重编译**，重启节点即可。
> `-DCMAKE_BUILD_TYPE=Release` 打开 `-O2`，60 Hz 下很关键。

### 3.2 预期输出

```
Starting >>> robomini_interfaces
Finished <<< robomini_interfaces [3.2s]
Starting >>> robomini_vision_cpp
Finished <<< robomini_vision_cpp [12.4s]

Summary: 2 packages finished [16.1s]
```

### 3.3 常见编译错误与处置

| 报错关键字 | 原因 | 处置 |
|---|---|---|
| `Could not find a package configuration file provided by "robomini_interfaces"` | 没先编接口包 | 先 `colcon build --packages-select robomini_interfaces`，再编本包 |
| `Could not find a package configuration file provided by "OpenCV"` | 缺 `libopencv-dev` | `sudo apt install libopencv-dev` 后重编 |
| `fatal error: opencv2/core.hpp: No such file` | 同上 | 同上 |
| `Could not find ... "rclcpp"` | 没 source ROS 或写错依赖 | `source /opt/ros/jazzy/setup.bash` 后重编 |
| `error: 'SOLVEPNP_IPPE' is not a member of 'cv'` | OpenCV 版本 < 4.1 | `sudo apt install libopencv-dev` 确保 ≥ 4.6；否则把 `solver.cpp` 里的 `cv::SOLVEPNP_IPPE` 改成 `cv::SOLVEPNP_ITERATIVE` |
| `undefined reference to robomini_vision_cpp::...` | 改过源文件但没重编 | 删 `build/robomini_vision_cpp` 后重编 |
| `gtest` 相关失败 | 没装 `ros-jazzy-ament-cmake-gtest` | 可忽略（CMake 里是 QUIET + 可选）；要跑测试则 `sudo apt install ros-jazzy-ament-cmake-gtest` |

### 3.4 编译产物位置

```bash
ls install/robomini_vision_cpp/lib/robomini_vision_cpp/
```

期望：`auto_aim  debug_view  calib_recorder  parity_dump  synth_verify`

### 3.5 把环境写进 `.bashrc`（省得每次 source）

```bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'source ~/robomini_sim/ros2_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

---

## 4. 两道自检：不启动仿真先证明算法对

> **这一节是整个教程最重要的部分。** 跑完这两关，你就知道问题只可能出在环境/接口，
> 而不可能出在算法。全程 5 分钟。

### 4.1 第一关：跨语言等值校验（数学移植有没有走样）

```bash
ros2 run robomini_vision_cpp parity_dump > /tmp/parity_actual.txt
cat /tmp/parity_actual.txt
```

期望内容（10 行）：

```
cv_to_pitch(0.05,-0.02,3.0)	0.050000000 3.036000000 0.095000000
pitch2world(0.3,3.0,0.2|yaw0.1,p0.25)	0.013251574 2.872932117 0.935994362
world2pitch(0.3,3.0,1.05|yaw0,p0.2286)	0.300000000 3.159898704 0.342841337
ballistic(3.0,0.7,v12)	0.334792244
ballistic(5.0,-0.2,v12)	0.132558680
solve_aim1_yaw_pitch_dist	-0.113051445 0.568479535 2.901347403
solve_aim2_yaw_pitch_dist	0.461870995 0.255066918 3.353084051
drag_k15_d4.0_h0.5_v12	0.354714149
drag_k30_d4.0_h0.2_v12	0.530334709
drag_k30_d4.0_h0.5_v12_infeasible	1.000000000
```

然后自动对比：

```bash
cd ~/robomini_sim/ros2_ws/src/robomini_vision_cpp
python3 tools/compare_parity.py tools/PARITY_EXPECTED.txt /tmp/parity_actual.txt
```

预期输出（10 行 PASS 后跟总结）：

```
期望 10 条，实际 10 条（容差 1e-6）
[PASS] cv_to_pitch(0.05,-0.02,3.0)          最大偏差 0.00e+00
...
✅ 数学与已验证的 Python 实现完全一致（坐标系/弹道/转角解算）
```

预期最后一行：

```
✅ 数学与已验证的 Python 实现完全一致（坐标系/弹道/转角解算）
```

**含义**：相机系→枪管系的变换、弹道（真空解析 + 带阻力数值）、云台转角（含枪口偏移迭代）
三块数学与已验证实现一致。**这一关过了，任务 3 的数学就是对的。**

### 4.2 第二关：合成图像端到端自测（识别 + PnP + 解算 + 弹道闭环 + 跟踪）

```bash
ros2 run robomini_vision_cpp synth_verify
```

预期（14 项 `[PASS]`）：

```
[PASS] 检测：亮着的 4 个靶板全部检出（off 不误检） — 实际 4 个簇
[PASS] 灯态：pending 恰好 1 个 — pending=1
[PASS] 灯态：active 恰好 3 个 — active=3
[PASS] 检测：待激活靶中心像素误差 < 2 px — 0.5x px
[PASS] PnP：解算成功 — dist=3.04 m
[PASS] 解算：yaw 误差 < 0.3° — Δ=0.0xx°
[PASS] 解算：pitch 误差 < 0.3° — Δ=0.0xx°
[PASS] 解算：距离误差 < 2 cm — Δ=0.9x cm
[PASS] 弹道：按解算角度发射，脱靶 < 5 mm — 最近点 0.xx mm
[PASS] 流水线：lock 成功并给出 mode=1
[PASS] 灯态：只有 active 时不会误报 pending
[PASS] 检测：空画面零误检
[PASS] 跟踪：角速度估计跟随真值
[PASS] 跟踪：提前量命中 t+latency 的真值

✅ 全部通过
```

想同时把合成图存下来看（推荐，非常直观）：

```bash
ros2 run robomini_vision_cpp synth_verify /tmp/rune_synth
ls /tmp/rune_synth     # frame_raw.png（合成底图）、frame_annotated.png（标注结果）
xdg-open /tmp/rune_synth/frame_annotated.png
```

### 4.3 第三关（可选）：单元测试

> ⚠️ **工作区根是 `ros2_ws`，不是仓库根 `~/robomini_sim`。** `colcon build` 和 `colcon test`
> 必须在**同一个目录**（`~/robomini_sim/ros2_ws`）里跑，否则报
> `Has this package been built before?`。

```bash
cd ~/robomini_sim/ros2_ws                   # ← 注意是 ros2_ws
source /opt/ros/jazzy/setup.bash
colcon test --packages-select robomini_vision_cpp
colcon test-result --verbose | tail -20
```

期望 `test_geometry` 里 7 个用例全 PASS。

没装 gtest 时测试目标不会生成（`colcon test` 报 0 个测试，不算失败）：

```bash
sudo apt install -y ros-jazzy-ament-cmake-gtest
```

> 这一关是**可选**的：`synth_verify` 的 14 项断言覆盖面更大（含 PnP、弹道闭环、跟踪）。

### 4.4 自检没过怎么办（按症状定位）

| 失败项 | 最可能的原因 | 查这里 |
|---|---|---|
| `parity` 里 `cv_to_pitch` 不对 | 相机→枪管的旋转矩阵写错 | `src/geometry.cpp` 的 `R_PITCH_FROM_CV()`：必须是 `[[1,0,0],[0,0,1],[0,-1,0]]` |
| `parity` 里 `world2pitch` 不对 | 旋转矩阵求逆写错 | `world_to_pitch_pose()` 用的是 `R.transposed()` |
| `parity` 里 `ballistic(...)` 不对 | 真空解析解符号写反 | `ballistic_vacuum()`：`atan2(v² - sqrt(disc), g·d)` |
| `parity` 里 `drag_...` 不对 | 阻力积分或区间扫描写错 | `drag_vertical_at_range()` / `ballistic_drag()` |
| `parity` 里 `solve_aim` 对不上 | 枪口偏移迭代次数/限位 | `solve_aim()` 的 4 次不动点迭代 + `clamp` |
| `synth_verify`: 检测簇数为 0 | HSV 门限或最小面积 | `config/aim_params.yaml` 的 `detect.sat_min / val_min / min_area` |
| `synth_verify`: pending 不唯一 | 聚类半径 | `detect.cluster_scale`（合成图里应 3.2） |
| `synth_verify`: PnP 失败 | `bar_half_diag` 与合成图不一致 | `target.bar_half_diag` 必须是 `0.0475` |
| `synth_verify`: 跟踪项失败 | `latency_s` / `rate_window` | `solve.latency_s=0.09`、`solve.rate_window=0.12` |

> 这些都是**参数或常量**问题，不涉及架构。照表改完重新 `colcon build` 即可。

---

## 4.5 ⚠️ 编 Gazebo 系统插件（**首次运行必做，否则仿真只有相机能用**）

`gz_plugins/` 是**独立 CMake 工程**（不是 colcon 包），`colcon build` 不会编它。
没编它的典型症状：

* `/camera/image_raw` 有数据（相机是 SDF 模型自带）→ 看起来"仿真在跑"
* 但 `/rune/blue/state`、`/launcher/blue/state` **完全没数据**
* 于是 `launcher_node` 读不到状态 → `/gimbal_to_vision` 无数据；`rune_referee` 也发不出 `/rune/state`
* 视觉节点只能看到靶（如果场里有灯）但云台不动、无法命中

### 4.5.1 依赖：ROS Jazzy 自带 vendored gz，**不要**去 apt 装 `libgz-*-dev`

ROS 2 Jazzy 把 Gazebo Harmonic 作为 **vendored 包**装在这里：

```
/opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8/gz-sim8-config.cmake
/opt/ros/jazzy/opt/gz_transport_vendor/ ... 等
```

所以 `apt install libgz-sim8-dev` 会报 **`E: Unable to locate package`** —— 那是正常的，
不需要装。只要把 vendor 前缀加进 `CMAKE_PREFIX_PATH` 即可（下面的脚本已自动处理）。

> 自检：`ls /opt/ros/jazzy/opt/ | grep gz` 能看到一串 `gz_*_vendor` 就说明齐全。

### 4.5.2 编译安装（不需要 sudo，装到 `gz_plugins/install/lib/`）

**推荐：用附带脚本（自动收集 vendor 前缀 + 编 + 装 + 验证）**

```bash
chmod +x ~/robomini_sim/scripts/build.sh          # zip 解压常丢执行位
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/build_gz_plugin.sh
```

**手动版**（想把步骤看清楚时用）：

```bash
source /opt/ros/jazzy/setup.bash
# 把 vendored gz 全加进 CMake 搜索路径
export CMAKE_PREFIX_PATH="$(for d in /opt/ros/jazzy/opt/gz_*_vendor; do printf '%s:' "$d"; done)$CMAKE_PREFIX_PATH"

cd ~/robomini_sim/gz_plugins
cmake -B build -S . -DCMAKE_BUILD_TYPE=RelWithDebInfo     # 配置（应打印 plugin will install to: .../gz_plugins/install）
cmake --build build -j"$(nproc)"                          # 编译
cmake --install build                                     # 安装
ls install/lib/librobomini*.so                            # 必须看到 librobomini_sim_system.so
```

> ⚠️ `scripts/build.sh` 若报 **`Permission denied`**，是 zip 解压丢了执行位：
> 用 `bash scripts/build.sh`，或先 `chmod +x scripts/build.sh`。
> 它内部也是"先 cmake 编 gz 插件、再 cd ros2_ws && colcon build"。

等价的手动版：

```bash
cd ~/robomini_sim/gz_plugins
cmake -B build -S . -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j"$(nproc)"
cmake --install build
ls install/lib/librobomini*.so        # 必须看到 librobomini_sim_system.so
```

### 4.5.3 验证

```bash
ls ~/robomini_sim/gz_plugins/install/lib/librobomini*.so
```

`sim.launch.py` 会自动搜索 `gz_plugins/**/libRobomini*.so` 并加进 `GZ_SIM_SYSTEM_PLUGIN_PATH`，
**编好后重启仿真即可**，不用手动设环境变量。

## 5. 启动仿真 + 冒烟检查

### 5.1 终端 A：起仿真

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py
```

**关键日志（必须看到）**：

```
[RobominiSim] rune blue: 20 light-bar visuals resolved (5 targets x 4 bars)
[RobominiSim] rune blue lights applied: active active off active active
[launcher_node] ... fire_rate=3.0/s gimbal_to_vision=100Hz
```

- `20 light-bar visuals resolved` = 灯条可视化就绪（没有这行画面里就没有灯，识别必然失败）
- 想让 Gazebo 弹窗：`ros2 launch robomini_sim sim.launch.py gui:=true`

**常用参数**：

| 参数 | 默认 | 何时改 |
|---|---|---|
| `side` | `blue` | 打红方：`side:=red`（同时把 yaml 的 `detect.team` 改 `red`） |
| `ammo_mode` | `unlimited` | 正式计分可改 `counting`（注意超发扣分） |
| `partition` | `robomini` | **同网多队同时跑必须各设唯一值**，如 `partition:=teamA` |

### 5.2 终端 C：冒烟检查

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/smoke_check.sh
```

期望（12 项 PASS）：

```
[PASS] ros2 命令可用
[PASS] robomini_vision_cpp 已编译
[PASS] robomini_interfaces 已编译
[PASS] 话题存在 /clock
[PASS] 话题存在 /camera/image_raw
[PASS] 话题存在 /camera/camera_info
[PASS] 话题存在 /gimbal_to_vision
[PASS] 话题存在 /rune/blue/state
[PASS] /clock 频率 59.x Hz（期望 40~70）
[PASS] /camera/image_raw 频率 59.x Hz（期望 50~70）
[PASS] /gimbal_to_vision 频率 99.x Hz（期望 50~150）
[PASS] camera_info 的 fx = 1108.51
[PASS] gimbal_to_vision.bullet_speed = 12.0 m/s
✅ 冒烟检查全部通过，可以进入下一步
```

任何 FAIL → 见 [第 12 节](#12-排障表)。

### 5.3 想单独看相机画面（可选）

```bash
ros2 run rqt_image_view rqt_image_view      # 左上角选 /camera/image_raw
```

应该能看到赛场和**发着蓝光的能量机关**。

---

## 6. 任务 1 + 任务 2：只看不打（终端 B）

对应：**任务 1「识别待激活/已激活灯效并标注」+ 任务 2「调用相机实时显示」**。

### 6.1 启动

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_vision_cpp vision.launch.py
```

> 默认 `control_mode:=1`（对准、不开火），只跟随不下发发射指令，练手安全。

### 6.2 应该看到什么

1. 弹出窗口 **`robomini vision`**：相机画面 + 标注；
2. 5 个靶板被框住：
   - 待激活靶 → **红色框 + 红色十字 + 标签 `pending n=4`**
   - 已激活靶 → **绿色框 + 标签 `active n=2`**
3. 左上角 HUD：

```
FPS 59.x  detect 1.xms
plates 5  pending=yes
PnP dist 3.04m  reproj 0.0xpx
aim yaw 12.34deg  pitch 9.87deg
rate yaw 0.11  pitch -0.02 rad/s  samples 42
cmd mode=1 locked=True
```

4. 画面中心黄色十字 = 相机光轴 = 枪管方向。

### 6.3 判定这一关过了的三条

| 标准 | 怎么确认 |
|---|---|
| 5 个靶板都框住、不漏 | 数框数；转动云台让靶进出画面再看 |
| **只有一个**红色 `pending` | 出现多个 → 调 `detect.cluster_scale` 调小 / `square_rtol` 收严 |
| `FPS ≥ 30` 且 `detect < 10ms` | HUD 直接读；低了先关 `publish_debug_image` |

### 6.4 留证据（交材料用）

**抓图**（技术文档配图）：

```bash
# 终端 B：Ctrl+C 后用这条重启，多给一个抓图目录
ros2 launch robomini_vision_cpp vision.launch.py save_snapshot_dir:=/tmp/rune_shots
# 在窗口里按 s 键
ls -lh /tmp/rune_shots
```

**录像**（展示视频素材）：

```bash
ros2 launch robomini_vision_cpp vision.launch.py \
  record:=true record_path:=/tmp/rune_stage1.mp4
# Ctrl+C 结束后确认大小
ls -lh /tmp/rune_stage1.mp4
```

### 6.5 只想验证"识别"不想开窗口（远程/服务器）

```bash
ros2 launch robomini_vision_cpp vision.launch.py headless:=true record:=true record_path:=/tmp/a.mp4
```

---

## 7. 任务 3：只对准不开火（终端 B）

对应：**任务 3「解算待激活靶位姿 + 计算枪管所需转角」**。

### 7.1 启动

```bash
# 终端 B：Ctrl+C 停掉 6.1，然后
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=1
```

### 7.2 三个终端同时看

> ⚠️ `ros2 topic echo` 会**一直占住终端**：三条命令堆在一个终端里跑，只有第一条会输出。
> **要么开三个终端各跑一条，要么用 `--once` / `-n 5` 只取几条。**
> 下面先给 `--once` 的自检版，连续观察再分终端。

```bash
# 在任意终端里逐条执行（每条都会立刻返回）
ros2 topic echo /vision_to_gimbal --once     # (1) 我们下发的指令
ros2 topic echo /gimbal_to_vision --once     # (2) 云台实际角度（与上面比对）
ros2 topic echo /rune/state --once           # (3) 裁判真值（仅对照，代码没用它）
```

连续观察就分三个终端，各跑一条（不带 `--once`）。

### 7.2b 一条命令完成闭环体检（推荐）

```bash
bash ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/tools/chain_check.sh
```

它会一次性打印四段：**频率**（相机/时钟/云台反馈）、**指令模式分布**（mode 0/1/2 各多少条）、
**闭环偏差**（指令 vs 实测的 Δyaw/Δpitch，带结论）、**裁判状态**（stage / target_states / score）。

典型的健康输出：

```
① 频率: /camera/image_raw : 59.9 Hz / /clock : 60.0 Hz / /gimbal_to_vision : 99.8 Hz
② 模式: 采样 20 条：mode=0 有 1 条, mode=1 有 19 条, mode=2 有 0 条
   ✅ 有正常指令（mode 0 偶发属于保护动作，看终端 B 的 WARN 日志判断原因）
③ 闭环: 指令 yaw=-0.1181 pitch=0.3173 / 实测 yaw=-0.1190 pitch=0.3168
   Δyaw=0.0009 rad (0.05°)  Δpitch=0.0005 rad (0.03°)
   ✅ 闭环收敛（任务 3 达成）
④ 裁判: stage: 0 / score: 0 / target_states = [ 2 2 1 2 0 ]
```

> **别用单次 `--once` 判断状态**：`--once` 只取"下一条消息"，很容易正好抽到偶发的
> `mode: 0` 保护帧（各字段全 0），看起来像"没工作"。用 `-n 20` 看分布，或用上面的脚本。

### 7.2c 丢目标搜索（打空一枪也不会卡死）

**这是比赛里最常见的死锁**，务必理解：

```
打中"最高"那个靶（极角 94.5°，云台仰角 ~25°）
        ↓ 新 pending 变成"最低"那个靶（极角 -121.5°，视线仰角只有 ~7°）
        ↓ 它落到画面底边之外 → 检出失败
        ↓ 若此时只发 mode=0（冻结云台）→ 永远回不来 ❌
```

**本包的解法**：连续 `search.lost_frames_to_search` 帧（默认 10 帧 ≈ 1 s）没检出待激活靶时，
自动进入**搜索**——按 `search.pitch`（默认 0.22 rad ≈ 圆环中心的视线仰角）并让 yaw 在
`±search.yaw_amplitude`（默认 ±0.55 rad ≈ ±31°）内以 `period_s`（默认 3 s）正弦来回扫，
指令 `mode=1`（动云台、不开火）。一旦重新检出 pending，立即退出搜索并重置跟踪器。

参数（`config/aim_params.yaml`）：

```yaml
search:
  enable: true
  lost_frames_to_search: 10   # 多少帧没目标后开始搜索
  pitch: 0.22                 # 搜索俯仰（对准圆环中心，保证 5 靶都进画面）
  yaw_center: 0.0             # 摆动中心
  yaw_amplitude: 0.55         # 摆动幅度（±31°）
  period_s: 3.0               # 一个来回的周期
```

HUD 上会显示 `cmd mode=1 搜索中（丢目标 N 帧）`。

> 如果你的场地里机关偏在一侧，把 `yaw_center` 设成那个方向即可（例如 `0.4`）。
> 若想临时关掉搜索：`search.enable: false`（回到原来的"冻结"行为）。

### 7.3 判定对准成功的标准

| 现象 | 含义 |
|---|---|
| `/vision_to_gimbal` 的 `yaw/pitch` 随靶移动而变化 | 解算在工作 |
| `/gimbal_to_vision` 的 `yaw` 逐步逼近上述 `yaw`，稳态差 < 1° | 伺服跟上 |
| `debug_view` 里红色十字稳定落在靶板中心（不是边缘） | 位姿解算正确 |
| HUD 的 `reproj` < 1 px | PnP 健康 |

### 7.4 快捷核对：手动发一条指令

```bash
ros2 topic pub --once /vision_to_gimbal robomini_interfaces/msg/VisionToGimbal \
  "{mode: 1, yaw: 0.0, pitch: 0.2, yaw_vel: 0.0, yaw_acc: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}"
```

云台应立刻抬到 pitch = 0.2 rad（≈11.5°）。
**如果这一步云台不动**，问题在仿真/接口侧，不在视觉 → 查第 12 节第 2 张表。

### 7.5 ⚠️ 关于 `/rune/state`

它带 `target_states` 真值。本包**只有 `calib_recorder`（离线标定工具）读它**，
判决路径完全不依赖它——考核要求"从图像识别"，评审会看代码。提交前自查：

```bash
cd ~/robomini_sim/ros2_ws/src/robomini_vision_cpp
grep -rn "RuneState\|rune/state" src/ include/ | grep -v calib_recorder
# 期望：没有输出
```

---

## 8. 打点校准（固定靶阶段）

目标：把 `yaw_bias / pitch_bias` 标到"指令角 = 命中角"。

### 8.1 切到固定靶（终端 C）

```bash
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode \
  "{mode: fixed, a: 0.0, omega: 0.0}"
```

期望 `success=True`。切回来：`"{mode: big, a: 0.0, omega: 0.0}"`（`a/omega` 传 0 = 合法范围内随机）。

### 8.2 开火并看回执

```bash
# 终端 B
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2

# 终端 C
ros2 topic echo /rune/hit        # valid: true 才算命中给分
ros2 topic echo /score --once    # 总分 / mode_hits / penalty
```

`/rune/hit` 三种结果的含义：

| 字段 | 含义 |
|---|---|
| `valid: true` | 命中有效靶且发射合法 → 出分 ✅ |
| `valid: false` + `was_pending: true` | 打中了靶，但这次发射不合法（多半是发球超额） |
| `was_pending: false` | 打错靶 → 存在系统性偏差，回到 7.3 检查 |

### 8.3 按现象调参数

```bash
gedit ~/robomini_sim/ros2_ws/src/robomini_vision_cpp/config/aim_params.yaml &
# 或 code / nano / vim
```

| 现象 | 改哪个 | 方向 |
|---|---|---|
| 弹着点系统性偏左/右 | `mount.yaw_bias` | 偏左加正值，偏右减；一次 `0.005`（≈0.29°） |
| 弹着点系统性偏高/低 | `mount.pitch_bias` | 偏高减，偏低加；一次 `0.005` |
| 近准远低 | `ballistic.drag_k` | `0.0 → 0.15 → 0.3 → 0.5` |
| 散布大 | `solve.latency_s` 微调 | 看 HUD `reproj` 是否稳定 |

改完**只需重启视觉节点**（编译时用了 `--symlink-install`）：

```bash
# 终端 B：Ctrl+C 后重跑
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2
```

### 8.4 三轮迭代法

1. 打 3 发，记 `/rune/hit` 的 `valid` 与画面落点方向；
2. 只改**一个**参数（yaw 或 pitch），量级 `0.005 rad`；
3. 再打 3 发，确认往好的方向变化；
4. 收敛到连续 3 发 `valid: true` 即完成。

---

## 9. 任务 4：开火并跑完四个阶段

### 9.1 四阶段

```
fixed → random_fixed → small → big → small → big → ...
```

每阶段需**依次命中 5 个不同靶**；`auto_advance:=true`（默认）自动进入下一阶段。
分值：fixed 15/30、random_fixed 20/40、small 25/50、big 30/60（manual / auto）。

### 9.2 完整跑一遍

**终端 A** 保持仿真不动。**终端 B**：

```bash
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2 \
  record:=true record_path:=/tmp/rune_full.mp4
```

**终端 C** 盯状态：

```bash
watch -n 0.5 'ros2 topic echo /rune/state --once | grep -E "stage|score|targets"'
ros2 topic echo /rune/hit
ros2 topic echo /score
```

`stage` 含义：`0`=fixed、`1`=random_fixed、`2`=small、`3`=big。
`score` 递增且 `mode_hits` 对应下标 +1 = 该阶段命中被计入 ✅。

### 9.3 旋转阶段（small / big）打不中的调法

按顺序试：

1. **确认前馈在发**：`ros2 topic echo /vision_to_gimbal` 里 `yaw_vel` 应非 0（约 ±0.2~0.5 rad/s）；
2. **落后就加大 `solve.latency_s`**：`0.09 → 0.11 → 0.13`（一次 20 ms）；超前则反向；
3. **抖就限幅**：`solve.max_rate` 从 `8.0` 降到 `4.0`；
4. **仍差一点**：`fire_shots: 1 → 2`（旋转靶容错一次）。注意 `ammo_mode:=counting` 时超发扣分。

### 9.4 调试用的服务

```bash
ros2 service call /rune/next_stage std_srvs/srv/Trigger "{}"   # 强制下一阶段
ros2 service call /rune/reset      std_srvs/srv/Trigger "{}"   # 复位机关（分数清零）
ros2 service call /sim/reset       std_srvs/srv/Trigger "{}"   # 整体复位
```

---

## 10. 出提交材料（视频 / 图 / 文档）

### 10.1 展示视频

```bash
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2 \
  record:=true record_path:=/tmp/rune_demo.mp4
```

- 录到"**打完 small 或 big 一个完整阶段**"最有说服力；
- 想同时有 Gazebo 场面：终端 A 用 `gui:=true` 起仿真，再用系统录屏（OBS / `Ctrl+Alt+Shift+R`）；
- 检查：`ls -lh /tmp/rune_demo.mp4`、`ffprobe /tmp/rune_demo.mp4`。

### 10.2 技术文档配图（3~5 张）

窗口内按 `s` 抓图（需 `save_snapshot_dir:=/tmp/rune_shots`），建议抓：

1. 五个靶板全框住 + 一个红色 pending 的全景；
2. HUD 放大图（含 `PnP dist / reproj / aim yaw,pitch`）；
3. small/big 阶段一帧（说明有提前量）；
4. `/rune/hit` 出现 `valid: true` 的终端截图；
5. （可选）`synth_verify` 的 14 项 PASS 终端截图 —— 证明算法可复现。

### 10.3 文档要写的 4 个技术要点

1. **灯态判据**：4 根灯条=待激活，2 根=已激活（依据 `gz_plugins/src/RobominiSim.cc::ApplyLights`）；
2. **PnP 用灯条**：4 条中心距靶心 ±0.0475 m 构成正方形 → `SOLVEPNP_IPPE` + `solvePnPRefineLM`；
3. **相机→枪管变换**：`t=(0,0.036,0.075)`、`R=Rz(+90°)`，光学轴落到 `pitch_link` 的 +Y；枪口 0.095 m 偏移用 4 次不动点迭代；
4. **提前量**：视线角速度最小二乘估计 → 90 ms 外推 → `yaw_vel/pitch_vel` 速度前馈。

---

## 11. 参数速查表

> 文件：`~/robomini_sim/ros2_ws/src/robomini_vision_cpp/config/aim_params.yaml`
> 改完**重启视觉节点**即可（`--symlink-install` 前提下）。

| 段落 | 参数 | 默认 | 作用 | 何时调 |
|---|---|---|---|---|
| 顶层 | `control_mode_default` | 1 | 0 不动/1 对准/2 开火 | 调试 0/1，实战 2 |
| 顶层 | `fire_tolerance` | 0.012 | 允许开火的角度容差 rad | 更严格 → 0.008 |
| 顶层 | `fire_confirm_frames` | 3 | 连续满足帧数 | 抖动误开火 → 5 |
| 顶层 | `fire_shots` | 1 | 每靶最多几发 | 旋转靶 → 2 |
| 顶层 | `fire_rearm_angle` | 0.05 | 换靶判定角 rad | 换靶后不开火 → 0.03 |
| `camera` | `use_camera_info` | true | 用 camera_info 覆盖内参 | 保持 true |
| `mount` | `yaw_bias`/`pitch_bias` | 0 | 零位偏差 rad | **打点校准** |
| `target` | `bar_half_diag` | 0.0475 | 灯条到靶心距离 m | **不要改**（SDF 实测） |
| `detect` | `team` | blue | 阵营颜色 | 打红方 → red |
| `detect` | `sat_min`/`val_min` | 90/70 | HSV 门限 | 漏检 → 70/50 |
| `detect` | `min_area` | 18 | 灯条最小面积 px | 远处漏检 → 10 |
| `detect` | `cluster_scale` | 3.2 | 聚类半径系数 | 合并/分裂问题 |
| `detect` | `square_rtol` | 0.35 | 4 灯条共圆容忍 | 误报 pending → 0.25 |
| `solve` | `max_reproj_err` | 4.0 | PnP 误差上限 px | 抖动 → 2.0；频繁失败 → 8.0 |
| `solve` | `lock_frames` | 3 | 锁定帧数 | 更快响应 → 2 |
| `solve` | `latency_s` | 0.09 | 提前量总延迟 s | **旋转靶打不中首调项** |
| `solve` | `max_rate` | 8.0 | 前馈上限 rad/s | 抖 → 4.0 |
| `ballistic` | `drag_k` | 0.0 | 二次阻力系数 | 远处偏低 → 0.15/0.3/0.5 |
| `ballistic` | `max_range` | 8.0 | 超过不打 | 远射 → 加大 |

---

## 12. 排障表

### 12.1 视觉侧

| 症状 | 先敲这条 | 处置 |
|---|---|---|
| `Package 'robomini_vision_cpp' not found` | `ros2 pkg prefix robomini_vision_cpp` | 没编译/没 source → 回第 3 节 |
| 窗口不弹（Qt 报错） | `echo $DISPLAY` | 远程 → 加 `headless:=true`，用 `record:=true` 看录像 |
| 有画面但**零个框** | `ros2 topic echo /camera/camera_info --once` | ①`detect.team` 不对；②`sat_min/val_min` 各降 20；③桥接到对方相机 |
| 多个 pending | HUD `plates` | `cluster_scale` 调小、`square_rtol` 收严 |
| 两靶被并成一框 | 同上 | `cluster_scale` 调大 |
| 一直 `PnP 解算失败` | HUD `reproj` | 遮挡/太远 → `min_area` 降低；`max_reproj_err` 放宽 |
| `cmd mode=0` + `弹道无解` | 目标是否 > 8 m | `ballistic.max_range` 加大 |
| FPS 很低 | `top` | 关 `publish_debug_image`；确认 `-DCMAKE_BUILD_TYPE=Release` |

### 12.2 仿真/接口侧

| 症状 | 命令 | 处置 |
|---|---|---|
| 没有 `/camera/image_raw` | `ros2 topic list \| grep camera` | 仿真没起/桥接失败；看终端 A 有无 bridge 报错 |
| `/clock` 不是 ~60 Hz | `ros2 topic hz /clock` | 仿真被暂停（Gazebo 窗口点播放） |
| 手动 pub 云台不动 | 第 7.4 节命令 | 桥接/`launcher_node` 没起；`ros2 node list` 查 |
| 多队互相串台 | — | 各设 `partition:=xxx` |
| 命中但 `valid: false` | `ros2 topic echo /score` 看 `penalty` | `counting` 模式超发扣分 → 改回 `unlimited` 或减少 `fire_shots` |

### 12.3 抓日志

```bash
ros2 launch robomini_vision_cpp vision.launch.py 2>&1 | tee /tmp/vision.log
grep -iE "error|fail|warn" /tmp/vision.log
```

---

## 13. Git 提交

考核要求「代码须用 Git 管理并附仓库地址」。

### 做法 A：整个工作区一个仓库（最简单）

```bash
cd ~/robomini_sim
mv .git .git.upstream            # 摘掉上游历史，避免混在一起
git init
cat > .gitignore <<'EOF'
build/
install/
log/
__pycache__/
*.pyc
*.mp4
EOF
git add .
git commit -m "feat: ROBOMINI 能量机关自瞄视觉（识别/位姿/转角/提前量）"
git remote add origin <你的仓库地址>
git branch -M main
git push -u origin main
```

### 做法 B：只把视觉包独立成仓库

```bash
cd ~/robomini_sim/ros2_ws/src/robomini_vision_cpp
git init
printf 'build/\n__pycache__/\n*.pyc\n' > .gitignore
git add .
git commit -m "feat: robomini_vision_cpp 视觉算法包（C++/OpenCV）"
git remote add origin <你的仓库地址>
git push -u origin main
```

提交前跑一遍反绕题自查（第 7.5 节那条 grep）。

---

## 14. 代码导读：哪个文件对应哪道题

```
robomini_vision_cpp/
├── include/robomini_vision_cpp/*.hpp      接口声明（含推导注释）
├── src/
│   ├── config.cpp           参数 + 极简 YAML 解析（不依赖 yaml-cpp）
│   ├── geometry.cpp         ★任务3★ 坐标系变换 / 弹道 / 云台转角（纯标准库）
│   ├── detector.cpp         ★任务1★ 灯条检测 + 靶板聚类 + 灯态判别
│   ├── solver.cpp           ★任务3★ 四点 PnP（SOLVEPNP_IPPE + RefineLM）
│   ├── tracker.cpp          ★任务4★ 锁定 / 角速度估计 / 提前量
│   ├── pipeline.cpp         把上面串成"一帧 → 一条云台指令"
│   ├── render.cpp           ★任务1★ 标注绘制（框、十字、HUD）
│   ├── auto_aim_node.cpp    主节点：订阅相机+云台，发布 /vision_to_gimbal
│   ├── debug_view_node.cpp  ★任务2★ 实时显示 + 录像 + 抓图
│   └── calib_recorder.cpp   阈值标定录像（**仅调试**，会读 /rune/state）
├── tools/
│   ├── parity_dump.cpp      跨语言等值校验（纯标准库）
│   ├── compare_parity.py    等值对比脚本（容差 1e-6）
│   ├── synth_verify.cpp     合成图像端到端自测（14 项断言）
│   └── smoke_check.sh       环境冒烟检查（12 项）
├── test/test_geometry.cpp   gtest 单元测试（7 个用例）
├── config/aim_params.yaml   全部可调参数
└── launch/vision.launch.py  一键起"自瞄 + 显示"
```

**为什么数学放在 `geometry.cpp` 且不依赖 OpenCV/ROS**：这样 `parity_dump` 能在任何机器上
编译运行，把"数学对不对"和"ROS 对不对"彻底分开验证——这也是本教程第 4 节的基础。

**与 Python 版（`robomini_vision`）的关系**：完全等价的两套实现，共用同一份
`PARITY_EXPECTED.txt` 与同样的 `aim_params.yaml`。Python 版已在本机通过全链路验证，
C++ 版的数学按第 4.1 节对比即可确认一致。

---

## 15. 一页纸检查清单

```
□ 环境：g++ / cmake / pkg-config opencv4 都有；ls /opt/ros 有 jazzy；gz --versions 有 8.x
□ 代码：ros2_ws/src 下有 robomini_interfaces / robomini_sim / robomini_vision_cpp
□ 编译：colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release 全绿
□ 自检①：parity_dump 对比 → "✅ 数学与 Python 实现完全一致"
□ 自检②：synth_verify → 14 项 PASS
□ 仿真：终端 A 日志有 "20 light-bar visuals resolved"
□ 冒烟：smoke_check.sh 12 项 PASS
□ 任务1/2：窗口里 5 个框、只有 1 个红 pending、FPS≥30
□ 取证：≥2 张抓图 + ≥1 分钟录像
□ 任务3：mode=1 下云台跟随，gimbal 角收敛到 vision 角 <1°
□ 校准：fixed 阶段连续 3 发 /rune/hit valid=true
□ 任务4：stage 0→1→2→3 都出分，/score 递增
□ 材料：视频、文档 4 要点、Git 仓库地址
□ 自查：grep /rune/state 只在 calib_recorder 里出现
```

---

---

## 16. 附录：在**没有 apt / 没有编译器**的受限环境里做预编译自检

> 适用场景：你在一个被 snap/容器限制的机器上（没有 `apt`、没有 `g++`、没有 ROS 头文件），
> 但想先确认这份 C++ 代码**能不能编译**，再拿去 ROS 环境里正式构建。

### 16.1 一次性搭工具链（不需要 root）

```bash
# 1) 编译器：PyPI 上的 ziglang 自带 clang + libc++（静态二进制，不污染系统）
python3 -m venv ~/cxxenv-venv
~/cxxenv-venv/bin/python -m pip install -i https://pypi.tuna.tsinghua.edu.cn/simple ziglang
ZIG=$(find ~/cxxenv-venv -path '*ziglang/zig' -type f | head -1)
$ZIG version        # 打印版本即成功

# 2) OpenCV 头文件（只为编译期检查，不需要 .so）
#    从 GitHub 经代理按 #include 链按需抓取，约 48 个文件
#    直接用本仓库附带的一键脚本更省事（见下）
```

本仓库自带一键脚本 `cxxenv/setup_cxx.sh`（内含"pip 装 zig + 抓 OpenCV 头文件 + 生成 overlay"）：

```bash
bash cxxenv/setup_cxx.sh                 # 装工具链
eval "$(bash cxxenv/setup_cxx.sh --env)" # 导出 ZIG / RV_CXXENV
```

### 16.2 跑预编译自检

```bash
bash tools/offline_compile_check.sh
```

预期输出：

```
=== 1. 逐文件编译（-Wall -Wextra） ===
  config.cpp                 OK
  geometry.cpp               OK
  detector.cpp               OK
  solver.cpp                 OK
  tracker.cpp                OK
  pipeline.cpp               OK
  render.cpp                 OK
  auto_aim_node.cpp          OK      ← 用 ROS 函数签名桩编译
  debug_view_node.cpp        OK
  calib_recorder.cpp         OK
  parity_dump.cpp            OK
  synth_verify.cpp           OK

=== 2. 链接并运行 parity_dump（纯标准库，可真正执行） ===
✅ 数学与已验证的 Python 实现完全一致（坐标系/弹道/转角解算）

✅ 全部源码可编译 + 数学与已验证实现一致
```

### 16.3 这套自检能保证什么、不能保证什么

| 能保证 | 不能保证 |
|---|---|
| 语法/类型错误不存在（对真实 OpenCV 4.10 头文件做检查） | 与真实 `rclcpp` 的兼容性（节点文件是用**函数签名桩**编译的） |
| 坐标系变换/弹道/转角解算与已验证实现**数值完全一致**（`parity_dump` 真跑） | OpenCV 的**链接**与运行（只有头文件，没有 `.so`） |
| 每个文件都过 `-Wall -Wextra` 无告警 | Gazebo/ROS 话题联调（必须真环境） |

所以第 4 节的"两道自检"仍然要在你的 ROS 环境里跑一遍——本地这套只是为了**提前把编译错误清零**。

> `cxxenv/rosstub/` 里的 `rclcpp`、`sensor_msgs`、`robomini_interfaces` 都是**签名桩**，
> 只用于编译检查，**绝不能**拿去构建或运行。

---

## 17. 常见问题 FAQ（都是真实踩过的坑）

### Q1. `Package 'robomini_vision_cpp' not found`

按顺序查，一步不过就停在那步：

```bash
pwd                                   # 应在 .../robomini_sim/ros2_ws
ls src/robomini_vision_cpp/package.xml  # 包在不在 src 里
echo $ROS_DISTRO                      # 应为 jazzy
ls install/                           # 有没有 install 目录（编译成功过吗）
echo $AMENT_PREFIX_PATH | grep ros2_ws  # source 了工作区吗
ros2 pkg prefix robomini_vision_cpp    # 现在认不认得
```

最常见的两个原因：**① 从没 `colcon build` 过；② 新开终端忘了 `source install/setup.bash`。**

### Q1b. `synth_verify` 里 `PnP：解算成功` FAIL（检测正常但解算失败）

先跑探针，它会打印每次求解尝试的结果：

```bash
ros2 run robomini_vision_cpp pnp_probe
```

探针输出分三段：**送进 PnP 的 4 个点**（含相对真值的像素偏差）、**各策略尝试**
（IPPE / SQPNP / EPNP / ITERATIVE，各试正序与反序）、**结果**（选中的策略、重投影误差、tvec）。

按结果对照处理：

| 探针输出 | 含义 | 处置 |
|---|---|---|
| 4 个点相对真值偏差 > 2 px | 检测到的灯条中心偏了 | 回检测环节：`detect.min_area` / `sat_min` 调整，或靶太远 |
| 各策略都是 `solvePnP 返回失败` | OpenCV 版本对共面四点支持异常 | 换 OpenCV（≥4.6），或把 `bar_half_diag` 检查一遍 |
| 各策略都是 `解在相机背后 (z<=0)` | 点序/镜像导致解翻到背面 | 本包已自动试反序；若仍失败请贴探针输出 |
| 最优策略重投影 `xx px > 4.00 px` | 门限太紧或点噪声大 | yaml 里 `solve.max_reproj_err` 放宽到 8.0 再试 |
| 探针 PASS 但 `synth_verify` FAIL | 两者版本不一致 | 重新 `colcon build` 并确认 `ros2 pkg prefix` 指向同一份 install |

### Q1c. `解算：距离误差 < 4 cm` 偶尔 FAIL

这是**深度精度的物理上限**，不是 bug。共面四点（基线仅 9.5 cm）的深度灵敏度是
`dz/dpx = z²/(f·a)`，3 m 处约 0.17 m/像素 —— 0.2 像素的量化误差就有 3.4 cm。

判断要不要管它，看另外两项：

| 现象 | 结论 |
|---|---|
| `yaw 误差 / pitch 误差 < 0.05°` 且 `脱靶 < 5 mm` | ✅ 瞄准是准的，深度偏差可忽略，不用管 |
| 角度误差也大 | 才是真问题：查 `bar_half_diag` 是否 0.0475、内参是否来自 camera_info |

真要让深度更准，唯一有效手段是**加大基线**（用靶板外轮廓 0.195 m 的四个角代替灯条中心），
本包为了识别鲁棒性选了灯条；比赛里瞄准不需要更准的深度。

### Q1d. `The message type 'robomini_interfaces/msg/...' is invalid`

**症状**：`ros2 topic echo /vision_to_gimbal` 能认出话题，但报消息类型无效。

**原因**：这个终端**没有 source 工作区**。`ros2` 命令来自 `/opt/ros/jazzy`，但自定义消息
`robomini_interfaces` 在 `ros2_ws/install` 里，没 source 就找不到（`source` 是终端状态，
与当前目录无关）。

```bash
# 当前终端补两行即可
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash

# 验证（应列出 5 个 msg + 1 个 srv）
ros2 interface list | grep robomini
```

**一劳永逸**（每个新终端自动生效）：

```bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'source ~/robomini_sim/ros2_ws/install/setup.bash' >> ~/.bashrc
```

若 source 后仍报错，说明接口包没装进 install：

```bash
ros2 pkg prefix robomini_interfaces || echo "没装"
cd ~/robomini_sim/ros2_ws && colcon build --packages-select robomini_interfaces
```

### Q1e. `/vision_to_gimbal` 的 yaw/pitch 一直不变，是不是卡住了？

**多半正常。** 先看 `stage`：

| stage | 靶 | 预期现象 |
|---|---|---|
| `0` fixed（开局默认） | **静止** | 角度恒定、`yaw_vel/pitch_vel = 0` 完全正常 |
| `1` random_fixed | 静止但会换靶 | 换靶瞬间跳变，其余时间恒定 |
| `2/3` small/big | 旋转 | 角度持续变化，`yaw_vel` 约 ±0.2~0.5 rad/s |

```bash
ros2 topic echo /rune/state --once          # 看 stage 与 target_states
ros2 topic echo /gimbal_to_vision --once    # 看云台是否已跟上我们的指令
```

只有在 `stage=2/3` 且角度仍恒定、`yaw_vel` 恒为 0 时才是真问题：查
`ros2 topic hz /camera/image_raw`（应 60 Hz）和终端 B 的日志。

**偶尔出现 `mode: 0`（其余字段全 0）是正常保护**：该帧没检出待激活靶，或相机 >0.3 s 无帧
触发看门狗。节点日志会说明原因：

```
[WARN] 指令切到 mode=0：未找到待激活靶
[WARN] 相机断流 0.42 s，下发 mode=0
```

### Q1f. 脚本里 `source /opt/ros/jazzy/setup.bash` 报 `AMENT_TRACE_SETUP_FILES: unbound variable`

**原因**：ROS 的 `setup.bash` 内部会展开未定义变量，而脚本开头有 `set -u`（nounset）时就会中止。

**处置**：source 前后临时关掉 nounset（仿真仓库自带的 `scripts/build.sh` 也是这么做的）：

```bash
set +u
source /opt/ros/jazzy/setup.bash
set -u
```

本包附带的 `tools/build_gz_plugin.sh`、`sync_to_home.sh --build` 已内置该处理；
如果你自己写脚本遇到，照上面三行改即可。

### Q1g. `parameter 'record_fps' has invalid type: ... setting it to {integer} is not allowed`

**原因**：rclcpp **不允许用整数覆写 double 参数**。`-p record_fps:=30` 传的是整数 → 直接抛
`InvalidParameterTypeException` 并 abort。

**两种处置**：

1. 加小数点（最省事）：
   ```bash
   ros2 run robomini_vision_cpp debug_view --ros-args -p record_fps:=30.0 -p headless:=true
   ```
2. 本包自 v1.1 起已内置容忍（`include/robomini_vision_cpp/param_util.hpp`）：先读命令行覆写的
   实际类型再按该类型声明，所以 `30` 和 `30.0` 都能用。受影响参数：
   `record_fps`、`snapshot_interval_s`、`command_rate`、`command_timeout`、`rate_hz`、`min_agree`、`interval_s`。

> 自己写节点时也要注意：`declare_parameter<double>("x", 1.0)` 遇到 `-p x:=2` 会崩。
> 用上面那个 `declare_number_param(*this, "x", 1.0)` 即可。

### Q2. 编译报 `Could not find "OpenCV"` / `opencv2/core.hpp: No such file`

缺 C++ 版 OpenCV 开发包：`sudo apt install libopencv-dev`。注意 Python 的 `pip install opencv-python`
**不带** C++ 头文件，装了也没用。

### Q3. 想在没有 apt / 没有编译器的机器上先验证代码能不能编译

见 [第 16 节](#16-附录在没有-apt--没有编译器的受限环境里做预编译自检)：
`bash cxxenv/setup_cxx.sh` 装 zig 编译器 + 抓 OpenCV 头文件，然后 `bash tools/offline_compile_check.sh`
一次编译全部源码 + 真跑 `parity_dump` 比对数学。

### Q4. `colcon build` 通过，但 `ros2 run ... auto_aim` 报参数文件找不到

`--symlink-install` 没加时，`config/*.yaml` 是复制进 install 的；此时不传 `config_file`
也能跑（节点用内置默认值，与 yaml 完全一致）。显式指定：

```bash
ros2 run robomini_vision_cpp auto_aim --ros-args   -p config_file:=$(ros2 pkg prefix robomini_vision_cpp)/share/robomini_vision_cpp/config/aim_params.yaml
```

### Q5. 窗口里一个框都没有

按这个顺序排：

1. `ros2 run rqt_image_view rqt_image_view` 看 `/camera/image_raw` —— 画面里到底有没有发光的靶？
2. 有发光靶但没框 → `detect.sat_min` 从 90 降到 70、`val_min` 从 70 降到 50；
3. 还是没有 → **阵营颜色搞错了**：`detect.team` 与仿真 `side:=` 必须一致；打红方还要注意
   bridge 用的是 `launcher_red` 的相机；
4. 都没有 → 回第 5.1 节确认日志里有 `20 light-bar visual resolved`。

### Q6. 能出 `pending` 但云台完全不动

先排除仿真侧：

```bash
ros2 topic pub --once /vision_to_gimbal robomini_interfaces/msg/VisionToGimbal \
  "{mode: 1, yaw: 0.0, pitch: 0.2, yaw_vel: 0.0, yaw_acc: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}"
```

云台不动 → 问题在仿真/桥接（不是视觉）；云台动 → 看我们节点的 `reason` 字段
（`ros2 topic echo /vision_to_gimbal` 之外，HUD 上直接写着 `未找到待激活靶 / PnP 失败 / 弹道无解`）。

### Q7. fixed 阶段能打中，small/big 全打空

按这个顺序调（**不要**去改 HSV 阈值，旋转靶的识别通常没问题）：

1. `solve.latency_s`：`0.09 → 0.11 → 0.13`（一次 20 ms），落后就加、超前就减；
2. `solve.max_rate`：抖就降到 `4.0`；
3. `fire_shots`：`1 → 2`（容错一次，但 `counting` 模式会扣分）；
4. 远处偏低再动 `ballistic.drag_k`。

### Q8. 命中但 `valid: false`

看 `/score` 的 `penalty`：`ammo_mode:=counting` 下超发每球扣 20 分。练习期用
`ammo_mode:=unlimited`，比赛时把 `fire_shots` 严格设成 1。

### Q9. 多队在同一局域网同时跑，云台乱转 / 靶乱跳

Gazebo 的 `GZ_PARTITION` 撞了。每人加自己的分区：

```bash
ros2 launch robomini_sim sim.launch.py partition:=你的名字
```

### Q10. 录出来的 mp4 打不开 / 只有几帧

`record_fps` 与实际帧率不符，或者 Ctrl+C 时编码器没 flush。两个办法：
① 用 `debug_view` 窗口里的 `s` 键抓 png 更稳；
② 录完确认 `ls -lh` 有大小，必要时 `ffmpeg -i 文件 -c copy 输出.mp4` 重封装。

## 附：三条命令的极简版

```bash
# 终端 A
ros2 launch robomini_sim sim.launch.py

# 终端 B（先只看，确认识别正常）
ros2 launch robomini_vision_cpp vision.launch.py

# 终端 B（开火 + 录像）
ros2 launch robomini_vision_cpp vision.launch.py control_mode:=2 \
  record:=true record_path:=/tmp/rune_demo.mp4
```

出问题把 `/tmp/vision.log` 与终端 A 的日志发出来，按日志定位。
