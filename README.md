# fielddeck-plugin-ros2

基于 **Fielddeck Plugin API 2** 的独立外部 ROS 2 插件仓库（兼容 `fielddeck >= 0.3.0`，当前版本 `0.3.0`）。提供 ROS 2 遥测接入、点云与代价图二进制打包（`FDP1`）、独立 WebSocket 二进制视频流（H.264 / JPEG）、键鼠/手柄运动控制、仓库仿真器、体素建图节点与 Jetson 无头 EGL/NVENC 原生仿真相机。

## 画廊 / Gallery

![fielddeck-plugin-ros2 Visual Gallery](gallery/showcase.png)

<details>
<summary>查看全部 6 张全分辨率原图（16:9 / 21:9 / 9:16 / 32:9 / 4:3 · 深浅双色）</summary>

| 编号 | 比例 | 主题 | 场景说明 | 原图 |
| --- | --- | --- | --- | --- |
| **a** | 16:9 | 深色 | ROS 2 运行总览（三维体素点云地图、`/video` 前视相机流、全局代价图与键盘速度遥控） | [a-dark-16x9-ros2-overview.png](gallery/a-dark-16x9-ros2-overview.png) |
| **b** | 21:9 | 浅色 | 导航与输入调试工作台（全局点云、全局/局部代价图与手柄/键盘双输入监视器） | [b-light-21x9-ros2-nav-input.png](gallery/b-light-21x9-ros2-nav-input.png) |
| **c** | 9:16 | 深色 | 移动终端竖屏现场巡检栈（前视相机实时画面、局部滚动代价图与键鼠急停遥控） | [c-dark-9x16-ros2-portrait.png](gallery/c-dark-9x16-ros2-portrait.png) |
| **d** | 32:9 | 深色 | 全景机器人监控与调试墙（点云、前视相机、全局代价图、GDB-TUI 源码断点与 htop） | [d-dark-32x9-ros2-ultrawide-gdb.png](gallery/d-dark-32x9-ros2-ultrawide-gdb.png) |
| **e** | 4:3 | 深色 | 4:3 工程联调站（实时激光扫描点云、全局三维地图与 C++ 体素建图节点 GDB-TUI 断点） | [e-dark-4x3-ros2-lidar-gdb.png](gallery/e-dark-4x3-ros2-lidar-gdb.png) |
| **f** | 16:9 | 浅色 | 导航双代价图底板叠加置顶浮动前视相机（Pin）与浮动键盘遥控窗格 | [f-light-16x9-ros2-floating-camera.png](gallery/f-light-16x9-ros2-floating-camera.png) |

</details>

## 功能概览

- **8 类可视化与控制窗口**：全局点云地图（`map3d`）、雷达扫描（`lidar`）、全局/局部代价地图（`globalCost` / `localCost`）、前视相机（`camera`）、GNSS 定位（`gps`）、键盘遥控（`keyboard`）与手柄输入（`gamepad`），附带「运行总览」「导航与建图」「输入调试」3 套预设画布。
- **二进制遥测打包**：支持按订阅协商 `FDP1` 二进制点云（`xyzi-milli-i32` / `xyzi-f64`）与有符号代价图（`grid-i8`），兼顾低带宽与原精度。
- **独立二进制视频流（`/video`）**：浏览器通过 WebCodecs 解码 H.264（缺失时自动回退至二进制 JPEG），支持自动/LAN/WAN 档位切换、按需 ROS 订阅、GStreamer 按需转码与时钟校准延迟统计。
- **互斥运动租约与导航目标**：支持键鼠、标准手柄与地图点击导航目标；服务端按客户端维护 450 ms 运动租约并在超时、断线或执行器异常时自动发布零速度。
- **独立仿真与建图工具**：
  - `sim/sim.py`：独立仓库 ROS 2 仿真器（`ROS_DOMAIN_ID=72`），提供统一几何模型下的点云、代价图、里程计、GNSS 与前视相机。
  - `sim/mapper.py`：基于时间戳匹配 TF 的固定坐标系体素建图节点。
  - `native/` + `scripts/build-camera.sh`：Jetson Orin 平台无头 EGL/GLES3 + NVENC 硬件编码仿真相机。

## 权限模型（RBAC）

| 能力 | 默认角色 | 说明 |
| --- | --- | --- |
| `ros2.read` | `viewer`, `operator`, `admin` | 订阅点云、代价图、里程计、GNSS 遥测与 `/video` 前视视频流 |
| `ros2.drive` | `operator`, `admin` | 键盘/鼠标/手柄速度控制（`cmd`）、紧急停车（`stop`）与导航目标（`goal`） |

## 兼容性与依赖

- **Fielddeck 核心**：`>= 0.3.0`（Plugin API 2）
- **目标主机外部依赖**（插件仅做只读 `module:rclpy` 检测，绝不自动安装）：
  - ROS 2 环境（如 Ubuntu 22.04 下的 ROS 2 Humble，含 `rclpy`、`geometry_msgs`、`sensor_msgs`、`nav_msgs`、`tf2_ros`）
  - Python 包：`numpy`、`Pillow`（转码按需使用系统 GStreamer Python 绑定 `gi`）

## 安装与启用

### 1. 注册外部插件目录

**方式一：通过环境变量 `FIELDDECK_PLUGIN_DIRS`**

```bash
export FIELDDECK_PLUGIN_DIRS="/opt/fielddeck-plugins/fielddeck-plugin-ros2"
export FIELDDECK_PLUGINS="system,services,terminal,files,ros2"
```

**方式二：通过 `~/.config/fielddeck/plugin-dirs` 与 `~/.config/fielddeck/plugins`**

```bash
mkdir -p ~/.config/fielddeck
echo "/opt/fielddeck-plugins/fielddeck-plugin-ros2" >> ~/.config/fielddeck/plugin-dirs
printf '%s\n' system,services,terminal,files,ros2 > ~/.config/fielddeck/plugins
```

### 2. 配置 ROS 2 启动环境（`~/.config/fielddeck/pre-start.sh`）

Fielddeck 核心启动脚本（`scripts/serve.sh`）不再硬编码 ROS 2 路径，而是在启动前自动 `source` 可选的 `~/.config/fielddeck/pre-start.sh` 钩子。将 ROS 2 环境写入该文件即可在 `fielddeck@gateway` 启动前加载 `rclpy` 与通信域配置：

```bash
cat <<'EOF' > ~/.config/fielddeck/pre-start.sh
selected_domain=${ROS_DOMAIN_ID:-72}
selected_localhost=${ROS_LOCALHOST_ONLY:-0}
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
export ROS_DOMAIN_ID="$selected_domain"
export FIELDDECK_MODE=${FIELDDECK_MODE:-simulation}
if [[ $FIELDDECK_MODE == simulation ]]; then
    export ROS_LOCALHOST_ONLY=1
else
    export ROS_LOCALHOST_ONLY="$selected_localhost"
fi
EOF
chmod 600 ~/.config/fielddeck/pre-start.sh
systemctl --user restart fielddeck@gateway
```

接入真实机器人时，在 `~/.config/fielddeck/environment` 中设置 `FIELDDECK_MODE=robot`、`ROS_DOMAIN_ID=<域号>`（如 `42`）和 `ROS_LOCALHOST_ONLY=0`，并停止仓库仿真器即可。

## 仓库仿真器与体素建图

### 启动仓库仿真器

```bash
# 直接在前台运行（自动 source ROS 2 并设置仿真域）
bash scripts/run-sim.sh

# 或安装为 systemd 用户服务
mkdir -p ~/.config/systemd/user
install -m 644 scripts/fielddeck-ros2-sim.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now fielddeck-ros2-sim.service
```

### 运行体素建图节点

机器人已有定位或里程计且存在 `map <- 雷达坐标系` TF 变换时，可独立运行体素建图节点将扫描点云累积输出到 `/map/points`：

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 sim/mapper.py --ros-args -p fixed_frame:=map \
    -p voxel_size:=0.16 -r /lidar/points:=/velodyne_points
```

## 编译 Jetson 原生仿真相机

在 JetPack / Jetson 平台上编译无头 EGL + GStreamer NVENC 共享库（输出至 `~/fielddeck-runtime/native/libfielddeck_camera.so`，支持通过 `FIELDDECK_CAMERA_LIB` 覆盖）：

```bash
pkg-config --modversion egl glesv2 gstreamer-app-1.0
gst-inspect-1.0 nvvidconv >/dev/null
gst-inspect-1.0 nvv4l2h264enc >/dev/null
bash scripts/build-camera.sh
```

编译或更新后重启 `fielddeck-ros2-sim.service`。若目标主机无 Jetson GPU/NVENC，仿真器会自动回退至 CPU JPEG 兼容模式。

## ROS 2 默认话题

| 功能 | 默认话题 | 消息类型 |
| --- | --- | --- |
| 激光扫描 | `/lidar/points` | `sensor_msgs/PointCloud2` |
| 全局累计点云 | `/map/points` | `sensor_msgs/PointCloud2` |
| 全局、局部代价图 | `/global_costmap/costmap`、`/local_costmap/costmap` | `nav_msgs/OccupancyGrid` |
| 前视 H.264 | `/camera/front/h264`、`/camera/front/h264/wan` | `sensor_msgs/CompressedImage`（Annex B AU） |
| 前视兼容图像 | `/camera/front/image_raw/compressed` | `sensor_msgs/CompressedImage`（JPEG / PNG） |
| GNSS | `/fix` | `sensor_msgs/NavSatFix` |
| 里程计 | `/odom` | `nav_msgs/Odometry` |
| 手动速度 | `/cmd_vel` | `geometry_msgs/Twist` |
| 导航目标 | `/goal_pose` | `geometry_msgs/PoseStamped` |

## 验证与测试

```bash
# 插件 API 2 清单、externalRequirements 与二进制打包校验
python3 checks/ros2_plugin_api2_smoke.py
python3 checks/packed_samples.py

# 前端二进制解包与视频解码队列测试
node checks/packed_samples.mjs
node checks/video_queue.mjs

# 关联 Fielddeck 核心的网关/插件集成测试（无需真实 ROS 图）
FIELDDECK_DIR=/path/to/fielddeck python3 checks/ros2_plugin_smoke.py
```

## 许可证

本项目基于 [MIT License](LICENSE) 开源。
