# Quectel Pi M2 空间探索机器人

[English](README.md) | [简体中文](README_zh.md)

[![QuectelPi](https://img.shields.io/badge/Platform-Quectel%20Pi-blue)](https://github.com/Quectel-Pi/)

本 Demo 基于 Quectel Pi M2 开发板，结合思岚 C1 激光雷达、MPU6050、USB 摄像头和幻尔麦轮小车套件，在无轮编码器条件下通过 RF2O 激光里程计与 IMU/EKF 融合估计运动，实现室内 2D 建图、自主定位导航和 Frontier 自主探索。用户通过手机或电脑浏览器即可查看地图与状态、手动驾驶、保存和加载地图、选择目标点导航并启动自主探索。

![Web 操作界面与实时建图](assets/demo-ros2-slam-robot.jpg)

**演示视频：**

https://github.com/user-attachments/assets/da30dcda-ff72-406a-8190-1728cfaab3e5

---

## 功能特性

- **麦克纳姆轮全向移动**：支持前进、后退、左右横移和原地旋转，四路直流电机经幻尔扩展板驱动。
- **无编码器运动估计**：RF2O 激光里程计 + MPU6050 角速度 + robot_localization EKF，输出连续局部里程计。
- **2D 激光建图**：SLAM Toolbox 实时建图，支持地图保存、加载导航和旧图续建。
- **自主导航与避障**：Nav2 选点导航、DWA 局部规划，前方停车守卫支持遇障停车、清障恢复和 30 秒绕行。
- **Frontier 自主探索**：自动选择未知区域边界并调用 Nav2，无有效前沿时结束探索。
- **手机/电脑 Web 操作**：地图、相机、任务、系统四页，中英文切换、急停、电压显示和空闲会话退出。
- **开箱即用部署**：预置 ARM64 Docker 镜像 + 最小运行包，提供部署、验证、回滚脚本和 AI 部署 Skill。
- **3D 打印支架**：提供摄像头支架和思岚 C1 雷达支架 STL 模型。

---

## 硬件配置

| 序号 | 配件                 | 数量 | 规格 / 说明                                                |
| ---- | -------------------- | ---- | ---------------------------------------------------------- |
| 1    | Quectel Pi M2 开发板 | 1    | 4 GB RAM，6 TOPS                                           |
| 2    | 幻尔麦轮小车套件     | 1 套 | 四轮麦克纳姆轮底盘、四路直流电机与扩展板                   |
| 3    | 思岚 C1 激光雷达     | 1    | RPLIDAR C1，含 USB 转接板                                  |
| 4    | MPU6050 传感器       | 1    | 六轴 IMU，I2C 地址 0x68                                    |
| 5    | USB 摄像头           | 1    | UVC 免驱                                                   |
| 6    | 安装支架             | 1 套 | 摄像头支架、雷达支架各 1 个，STL 见 `hardware/brackets/`   |
| 7    | 紧固件               | 1 套 | M3×8 螺丝 ×6（固定支架）、M2.5×8+6 铜柱 ×4（固定激光雷达） |

**硬件连接**

- M2 与幻尔扩展板通过 40pin 引脚直插，UART、I2C 均走该接口（`/dev/ttyS1`、`/dev/i2c-3`）。
- 四路直流电机接入扩展板电机驱动接口 M1–M4。
- MPU6050 用杜邦线接扩展板 IIC 接口，对应 `/dev/i2c-3`，地址 0x68。
- 思岚 C1 经 USB 转接板接 M2 USB（`/dev/ttyUSB0`）。
- USB 摄像头接入 M2 USB（`/dev/video0`）。
- 部署和取证时接入网线，实车会话前必须拔除。

**实物组装**

底盘、电机、麦轮和电池盒的安装沿用 [智能视觉小车组装说明](https://www.quectel.com.cn/quectel-pi-demo/%e6%99%ba%e8%83%bd%e8%a7%86%e8%a7%89%e5%b0%8f%e8%bd%a6) 中的“使用前组装说明”。

- 本 Demo 不安装超声波传感器、舵机云台和四路巡线传感器；
- 摄像头支架和雷达支架各用 M3×8 螺丝固定到底盘（共 6 颗），M2.5×8+6 铜柱用于将思岚 C1 固定在雷达支架上；
- 摄像头镜头朝车头前方；思岚 C1 固定在雷达支架上，扫描平面保持水平；
- 雷达支架和线缆不得遮挡 360° 扫描范围，摄像头视野不得被雷达或线缆遮挡；
- 安装前断开电池，螺丝不得顶到电机、轮子或电池。

---

## 快速开始

运行环境要求：

- Quectel Pi M2，Debian 13 ARM64，已安装 Docker；
- Python 3 与 `python3-venv`、curl、tar、用户级 systemd 和 SSH 服务；
- 有线网口为 `eth0`，USB 摄像头为 `/dev/video0`，根分区至少预留 3 GB；
- 手机或电脑可连接小车 Wi-Fi 热点（默认 `192.168.4.1`）。

发布包包含四个文件：ARM64 镜像、镜像校验、最小运行包和运行包校验。

### 方式一：直接在 M2 下载（推荐，无需开发机）

```bash
mkdir -p ~/projects/dist && cd ~/projects/dist
base=<发布文件下载地址>
for f in demo-ros2-slam-robot-humble-arm64.tar \
         demo-ros2-slam-robot-humble-arm64.tar.sha256 \
         demo-ros2-slam-robot-m2-runtime.tar.gz \
         demo-ros2-slam-robot-m2-runtime.tar.gz.sha256; do
  curl -fLO "$base/$f"
done
sha256sum -c demo-ros2-slam-robot-humble-arm64.tar.sha256 \
            demo-ros2-slam-robot-m2-runtime.tar.gz.sha256
tar -xzf demo-ros2-slam-robot-m2-runtime.tar.gz
```

M2 不方便联网时，可在电脑下载后通过 SCP 或 U 盘拷贝到 `~/projects/dist/`，保持四个文件与 `m2-runtime/` 的目录结构。

### 方式二：从开发机下发

```bash
board='user@host'
sha256sum -c demo-ros2-slam-robot-m2-runtime.tar.gz.sha256 &&
  tar -xzf demo-ros2-slam-robot-m2-runtime.tar.gz &&
  bash m2-runtime/scripts/push.sh \
    --image-tar demo-ros2-slam-robot-humble-arm64.tar --board "$board"
```

`push.sh` 只通过 SCP 传输发布文件，并在 M2 的 `~/projects/dist/` 校验后解压运行包。

### 首次安装

确认没有旧服务、工程源码或已标定的电机配置。未开启 Linger 时，先在 M2 执行 `loginctl enable-linger "$USER"`，并保持网线接入。

```bash
# M2 上直接执行（方式二改为 ssh "$board" '...'）
bash ~/projects/dist/m2-runtime/scripts/deploy.sh --initial
```

脚本会预检、导入镜像、创建 `.venv`、离线安装 pyserial、准备运行目录并启用常驻服务。默认 `hardware_enabled=false`，只能验证页面和感知链路；完成现场标定与安全确认后再启用电机。

### 更新、验证与回滚

以下命令在 M2 上执行；从开发机操作时在命令外再加一层 `ssh "$board" '...'`。

```bash
bash ~/projects/dist/m2-runtime/scripts/deploy.sh          # 更新已有服务
bash ~/projects/dist/m2-runtime/scripts/verify.sh --wait 30 # 验证待机与镜像一致性
bash ~/projects/dist/m2-runtime/scripts/rollback.sh         # 回滚上一版本（如有）
```

升级保留原有 `.venv`、地图、运行记录与电机配置；升级失败会自动恢复上一版本。

### 运行

常驻服务随 M2 开机自启。手机连接小车热点后访问：

```text
http://192.168.4.1:8767/
```

1. 车辆停稳、场地净空，并保留电源开关可随时断电；
2. 拔掉网线，在页面点击 **启动操作会话**，选择实时建图或已保存地图；
3. 进行手动建图、自主探索或地图选点导航；
4. 停止任务、确认停稳、在任务页保存地图，再结束会话并接回网线。

**运行结果**：待机页面显示最近保存的地图预览和实时电池电压；会话中显示 SLAM 地图、小车位姿、激光点、导航路线和相机画面。

### 开发者构建

需要 Docker Buildx、ARM64 构建支持、Python 3 与 pip，以及联网环境。

```bash
bash skills/rover-slam-deploy/scripts/fetch.sh --build
```

构建以实车镜像 `24cfe56acd65` 为依赖基准。[Dockerfile](Dockerfile) 固定基础镜像摘要和雷达驱动、RF2O 的源码提交。[docker/locks/](docker/locks/) 记录 ARM64 系统包、编译阶段差异及 Python 安装包版本和校验值。前端使用 [package-lock.json](frontend/package-lock.json)。请随源码保留这些文件。若指定版本无法下载或校验失败，构建会停止。依赖版本一致不保证两次导出的镜像文件哈希相同。

构建完成后 `dist/` 会生成镜像、最小运行包及校验文件。

### AI 一键部署

把 `skills/rover-slam-deploy/` 目录交给支持 Skill 的 AI 助手，并提供开发板 SSH 地址、镜像下载地址或本地镜像归档（可选源码仓库地址）。AI 将按 `SKILL.md` 完成镜像获取、下发、预检、首次安装或更新、验证和回滚。

AI 只负责部署与验证，不代替现场人员启动会话、驾驶、导航或探索。

**开发者文档**

- 部署与运维：`skills/rover-slam-deploy/SKILL.md`
- 配置说明：[assets/CONFIGURATION.md](assets/CONFIGURATION.md)
- 设计、操作和测试文档：见飞书 Demo 文档（链接待补充）

---

## 项目结构

```text
demo-ros2-slam-robot/
├── src/rover_control/        # 底盘、IMU、守卫、走廊门控
├── src/rover_web/            # FastAPI、WebSocket、会话、地图与导航
├── src/frontier_exploration/ # Frontier 选点与探索会话
├── frontend/                 # Vue 3 + TypeScript 操作界面
├── launch/                   # 传感器、建图、导航、相机启动文件
├── config/                   # Nav2、SLAM、EKF、AMCL、相机参数
├── docker/                   # 板端启动脚本与用户服务
├── skills/rover-slam-deploy/ # 部署、验证、回滚与 AI 部署 Skill
├── hardware/brackets/        # 摄像头与雷达支架 STL
├── web/                      # 只读预览与测试页面
├── assets/                   # README 配图与配置说明
├── dist/                     # 本地发布产物（未入库）
├── README.md                 # 英文说明
└── README_zh.md              # 中文说明
```

---

## 报告问题

如在使用过程中遇到问题，欢迎在[移远官方论坛](https://forumschinese.quectel.com/c/quectel-pi/58) 提交技术咨询，我们的技术支持团队将及时为您解答。

**项目地址：** https://github.com/weltonjiang/demo-ros2-slam-robot

欢迎在 [Issues](https://github.com/weltonjiang/demo-ros2-slam-robot/issues) 反馈问题或提交 Pull Request 改进此项目。
