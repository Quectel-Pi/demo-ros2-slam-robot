# 板端运行结构

## 常驻服务

`~/projects/demo-ros2-slam-robot/docker/rover-operator-base.service`（用户级 unit，`WantedBy=default.target`）：

- `ExecStartPre`：用 `.venv/bin/python` 同时导入 serial 和运行包内的停车模块做预检，失败即不启动。
- `ExecStart`：调用 `docker/run_m2_base.sh ~/projects/run-data/operator-web`。
- `ExecStop`：`docker stop --time 25 rover-operator-base`。
- `ExecStopPost`：用 `.venv/bin/python -m rover_control.motor_safety` 直接抢 `/dev/ttyS1` 补发四帧零占空比。这是容器退出后的最后一道停车保护，依赖 `.venv` 和 `runtime/rover_control/` 都在位。
- `Restart=always`、`RestartSec=5`、`SuccessExitStatus=143`。

启用自启需要 `loginctl enable-linger $(id -un)`，否则开机不会拉起用户服务。

## 容器启动逻辑

`docker/run_m2_base.sh` 先做硬断言，任一不满足直接退出：

```
base_image_id.txt 必须是 sha256:<64 hex>
docker image inspect 的 ID 必须与之一致
../corridor-precheck/motor_hw_config.json 存在且是文件
maps 目录存在
camera_device.txt 内容形如 /dev/video*
/dev/ttyS1、/dev/ttyUSB0、/dev/i2c-3 均为字符设备
/dev/ttyS1 当前用户可写
```

然后：

```
docker run --rm --init --pull=never --name rover-operator-base --network host
  --cap-drop ALL --security-opt no-new-privileges
  --group-add <maps 目录 gid>
  --device /dev/ttyS1 --device /dev/ttyUSB0 --device /dev/i2c-3 --device <camera>:/dev/video0
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=94
  -v maps:/maps -v runs:/operation-runs -v motor_hw_config.json:/run/rover/motor_hw_config.json:ro
  <image_id> python3 -m rover_web.rover_base --motor-config ... --maps /maps --runs /operation-runs
```

`--pull=never` 意味着镜像必须在本地，ID 不一致就重启循环。会话开始时同一容器内按需拉起 SLAM、Nav2、传感器；不需要额外 `docker run`，也不允许手动起同名容器（会抢 8767 和串口）。

## 运行数据

```
~/projects/run-data/operator-web/
├── base_image_id.txt     # 运行哪个镜像，改它并重启服务即切换
├── camera_device.txt     # 相机设备节点，如 /dev/video73
├── maps/                 # 持久地图，挂到容器 /maps
└── base/                 # 会话记录，挂到容器 /operation-runs
```

`~/projects/run-data/corridor-precheck/motor_hw_config.json` 是实车电机配置（首次默认 `hardware_enabled=false`，包含轮向、死区和限幅）。部署时保留板端已标定的配置。

## 设备

| 节点 | 用途 |
| --- | --- |
| `/dev/ttyS1` | 底盘串口 + 电压遥测，`1000000` 波特 |
| `/dev/ttyUSB0` | RPLIDAR C1 |
| `/dev/i2c-3` | MPU6050 |
| `/dev/video*` | USB 摄像头，实际节点会随插拔变化 |

## 会话与联锁

`GET /api/operator/session` 返回 `state`、`wired`、`idle_timeout_s`、`idle_remaining_s`、`maps`。

- 待机：`state=standby`、`wired=true`、`idle_remaining_s=null`。
- 网线插入时有线联锁生效，页面拒绝启动会话。部署验证必须在这个状态下做。
- 会话内连续空闲 300 秒自动结束；手动驾驶、导航、探索、存图、旧图匹配期间不计入空闲。
- 结束原因为 `ended_from_phone`、`idle_timeout`、`ethernet_reconnected` 等，见 `base/` 下会话记录。

## 常见日志特征

| 日志 | 含义 |
| --- | --- |
| `Motor bridge ready (hardware); cmd timeout 0.3s` | 底盘桥已拿到串口 |
| `Battery voltage available: 8.1 V` | 待机读到电压，串口正常 |
| `Robot pose transform unavailable ... target_frame does not exist` | 待机会话尚未建图，属正常 |
| `Robot pose outside freshness window: tf_age=...` | 定位链短暂滞后，非待机判定依据 |
| `Uvicorn running on http://192.168.4.1:8767` | 8767 已就绪 |
| `docker: Error response from daemon: ... no such image` | `base_image_id.txt` 指向未加载镜像 |

## 镜像来源

分发地址统一放在 `skills/rover-slam-deploy/scripts/sources.env`，占位为空字符串，由发布方填写后随技能一起分发。

| 顺序 | 来源 | 做法 | 注意 |
| --- | --- | --- | --- |
| 1 | 已有归档 | 放进 `demo-ros2-slam-robot/dist/`，或 `--archive` 指定 | 自动校验 SHA-256 与 tar 结构；有归档就不构建 |
| 2 | 下载地址 | `--image-url`，或填 `sources.env` | 从同目录下载镜像、运行包及两份校验文件，缺项终止 |
| 3 | 源码构建 | 无归档无地址时默认构建 | 需 buildx、QEMU、联网 |
| 4 | 都没有 | 向用户索取 | 不要自行猜测地址 |

源码完整性依据 `assets/source-manifest.txt`：以 `/` 结尾表示目录且要求非空，其余要求是文件。缺项先尝试从 Git 索引恢复缺失路径，再尝试从 `sources.env` 的仓库地址补拉，仍不全则停止。一致性判断优先用 git：工作区干净视为与仓库一致；有改动或非 git 源码视为无法确认，必须客户确认后加 `--allow-modified`。

构建直接在 `fetch.sh` 内执行 `docker buildx build --platform linux/arm64`，产物为 `dist/demo-ros2-slam-robot-humble-arm64.tar`，同步生成 `dist/demo-ros2-slam-robot-m2-runtime.tar.gz` 和两份同名校验文件。仅开发机使用完整源码。


## 预检项与修法

| 预检 FAIL | 修法 |
| --- | --- |
| 架构不是 aarch64 | 用 ARM64 归档，不要在板端构建 x86 镜像 |
| systemd 用户总线不可用 | `loginctl enable-linger $(id -un)`，重新登录 |
| 启动脚本检查失败 | 从同一发布包恢复 `docker/run_m2_base.sh`，确认服务用户可读并执行 `/bin/bash -n docker/run_m2_base.sh` 检查语法。systemd 通过 `/bin/bash` 读取此文件。 |
| 当前用户不在 docker 组 | `sudo usermod -aG docker $(id -un)` 后重新登录 |
| `.venv` 缺 pyserial | `~/projects/demo-ros2-slam-robot/.venv/bin/pip install --no-index ~/projects/dist/m2-runtime/pyserial-3.5-py2.py3-none-any.whl` |
| `base_image_id.txt` 无对应镜像 | 先 `docker load -i <归档>`，再写入 `sha256:...` |
| 相机节点不存在 | 按 `ls /dev/video*` 更新 `camera_device.txt` |
| 地图列表为空 | 恢复 `maps/`，不要从空目录起新部署 |
| 8767 非待机 | 等会话结束或请现场人员结束会话，不要强杀容器 |
