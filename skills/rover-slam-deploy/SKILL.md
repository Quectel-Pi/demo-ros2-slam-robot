---
name: rover-slam-deploy
description: Deploy, verify or roll back the Rover LiDAR SLAM board runtime, covering image switch, run-data setup and systemd standby. Use when asked to deploy, install, start or troubleshoot the M2 board. Not for on-site driving.
---

# Rover LiDAR SLAM 板端部署

仅向 M2 下发 ARM64 镜像、最小运行包及两份校验文件，并确认 8767 进入有线待机。脚本分两侧：`fetch.sh`、`push.sh` 在开发机跑，`preflight.sh`、`deploy.sh`、`verify.sh`、`rollback.sh` 在板端跑。

交付方式：把整个 `rover-slam-deploy/` 目录交给 AI，或让 AI 读取本文件后按步骤执行。目录自包含，不依赖其他文档。

## 硬边界

- 只做准备、部署、验证、回滚、排障。**不代替现场人员启停会话、驾驶、导航或探索**。
- 未获用户明确授权：不启停板端服务、不改 `motor_hw_config.json`、不插拔网线或设备、不重启板子。
- 首次安装前确认无旧服务，接入网线，首次安装后和每次升级前后都必须满足 `state=standby`、`wired=true`、无空闲倒计时；有实车会话时停止操作并告知用户。
- 任何“通过”结论都要有脚本输出或命令回显，不凭推断。

## 0. 先向用户索取信息

技能不内置任何账号、地址或路径，以下信息必须由用户提供，不要使用示例值或历史值：

| 需要的信息 | 用途 | 填在哪 |
| --- | --- | --- |
| 开发板 SSH 地址 `user@host` | 下发、预检、部署、验证 | `scripts/sources.env` 的 `ROVER_BOARD`，或 `push.sh --board` |
| 镜像下载地址（可选） | 没有本地归档时下载 | `ROVER_IMAGE_URL` |
| 源码仓库地址（可选） | 克隆源码或补全缺项 | `ROVER_REPO_URL` |

地址为空时，`push.sh` 会直接退出并提示索取，不会回退到任何默认值。板端路径以登录用户家目录为准（`~/projects/...`），服务文件使用标准目录。

## 环境常量

| 项 | 值 |
| --- | --- |
| 板端登录 | 由用户提供，形如 `user@host` |
| 宿主机运行目录 | `~/projects/demo-ros2-slam-robot`（内含 `.venv`，禁止删除） |
| 运行数据 | `~/projects/run-data/operator-web`（`base_image_id.txt`、`camera_device.txt`、`maps/`、`base/`） |
| 电机配置 | `~/projects/run-data/corridor-precheck/motor_hw_config.json`（只读挂载，禁止改） |
| 服务/容器 | `rover-operator-base.service` / `rover-operator-base` |
| 页面 | `http://192.168.4.1:8767/`（板端热点地址，现场网段不同则以实际为准），会话接口 `/api/operator/session` |
| 镜像内工程 | `/opt/demo-ros2-slam-robot` |

运行依据是 `base_image_id.txt` 里的 `sha256:` ID，不是镜像 tag。tag 同名会被覆盖，别用 tag 判断版本。

## 开发机准备发布文件（可选）

分发地址集中在 `scripts/sources.env`：`ROVER_IMAGE_URL`（镜像归档直链）和 `ROVER_REPO_URL`（源码仓库）。两项当前为空占位，由发布方填写。**为空时向用户索取，不要编造地址**。

先检测，不下载不构建：

```bash
bash demo-ros2-slam-robot/skills/rover-slam-deploy/scripts/fetch.sh --check
```

执行时按下面顺序判定，命中即停：

1. **有镜像归档** → 校验 SHA-256 与 tar 结构 → 直接进入发布步骤，不再构建。
2. **没有归档、有镜像地址** → 下载并校验。
3. **都没有、有源码** → 按 `assets/source-manifest.txt` 查完整性：
   - 缺文件：Git 工作区先从索引恢复缺失路径；否则从 `sources.env` 的仓库地址补拉缺项；两条都不行就停。
   - 与仓库比对：git 工作区无改动 → 直接构建；有改动或非 git 源码 → **停下等客户确认**，确认后加 `--allow-modified` 重新执行。
   - 在开发机构建 ARM64 镜像，用 `package-runtime.sh` 生成配套最小运行包及校验文件。显式 `--build` 会忽略旧归档，强制构建。
4. 镜像和源码都没有 → 向客户索取地址或文件。

```bash
bash demo-ros2-slam-robot/skills/rover-slam-deploy/scripts/fetch.sh          # 按上述顺序执行
bash demo-ros2-slam-robot/skills/rover-slam-deploy/scripts/fetch.sh --no-build  # 只检查补全，不构建
```

| 退出码 | 含义 | AI 的动作 |
| --- | --- | --- |
| 0 | 成功，已输出 `IMAGE_TAR=` | 进入发布步骤 |
| 2 | 参数错误或地址仍是占位符 | 修正参数或向客户索取地址 |
| 3 | 源码与仓库不一致 | 向客户确认，确认后加 `--allow-modified` |
| 4 | 没有可用镜像，源码也补不齐 | 向客户索取地址或文件 |
| 5 | 校验或构建失败 | 修复后重试，不要跳过校验 |

完整源码仅用于开发机构建。构建需要 Docker Buildx、ARM64 构建支持、Python 3、pip 和网络。使用预构建发布文件时直接从下文开始。只使用本次发布包内的脚本，遇到失败应先修正正式工程并重新打包，禁止临时改写或跳过预检。

## 发布、安装和验证

### 1. 准备发布文件

将同一次发布的以下四个文件放在开发机的同一目录。请保留原文件名，运行包中记录了配套镜像的 SHA-256，版本不匹配时禁止部署。

| 文件 | 用途 |
| --- | --- |
| `demo-ros2-slam-robot-humble-arm64.tar` | ARM64 Docker 镜像 |
| `demo-ros2-slam-robot-humble-arm64.tar.sha256` | 镜像校验 |
| `demo-ros2-slam-robot-m2-runtime.tar.gz` | 启动脚本、用户服务、停车保护、离线 pyserial、默认配置与部署脚本 |
| `demo-ros2-slam-robot-m2-runtime.tar.gz.sha256` | 运行包校验 |

M2 需要 Docker、Python 3 和 `python3-venv`、curl、tar、用户级 systemd 和 SSH 服务。使用能访问 Docker 和设备的普通用户，确认有线连接、网口为 `eth0`、相机为 `/dev/video0`，下发后根分区至少留 3 GB。相机节点不同时，在首次安装前将实际节点写入 `~/projects/run-data/operator-web/camera_device.txt`。已有配置不要覆盖。

### 2. 从开发机下发

在发布文件所在目录打开 Bash，替换 `user@host`。先核对 SSH 主机指纹并配置密钥登录。以下步骤中任一命令失败都应停止，解决问题后再继续。

```bash
board='user@host'
ssh -o BatchMode=yes "$board" 'uname -m'
image=demo-ros2-slam-robot-humble-arm64.tar
runtime=demo-ros2-slam-robot-m2-runtime.tar.gz
sha256sum -c "$runtime.sha256" &&
  tar -xzf "$runtime" &&
  bash m2-runtime/scripts/push.sh --image-tar "$image" --board "$board"
```

脚本只用 SCP 传输上述四个文件，在 M2 的 `~/projects/dist/` 校验后解压运行包。下文继续使用同一终端，首次安装和升级二选一。

### 3. 首次安装

确认没有旧服务、工程源码或已标定的电机配置。首次启用用户服务时，若未开启 Linger，在 M2 登录终端运行 `loginctl enable-linger "$USER"`。确认车辆停稳并保持网线接入。

```bash
ssh "$board" 'bash ~/projects/dist/m2-runtime/scripts/deploy.sh --initial'
```

脚本会预检、导入镜像、创建虚拟环境、离线安装 pyserial、准备数据目录并启用常驻服务。默认配置为 `hardware_enabled=false`，可验证页面和感知链路，不能驱动车轮。实车使用前需完成现场标定和安全确认。已有部署时脚本会拒绝首次安装。

### 4. 更新已有服务

先在手机端结束会话，确认车辆停稳，连接网线并等待有线待机。升级前可先运行 `deploy.sh --dry-run`，仅做校验和预检。

```bash
ssh "$board" 'bash ~/projects/dist/m2-runtime/scripts/deploy.sh'
```

升级保留原有 `.venv`、地图、运行记录与电机配置。镜像和宿主机运行文件均一致时跳过重启。升级失败时自动尝试恢复上一个镜像和运行文件。旧版工程的历史源码不会自动删除，首次迁移后应先核对备份和回滚需求，再单独清理旧文件，切勿删除整个工程目录。

### 5. 验证和回滚

```bash
ssh "$board" 'bash ~/projects/dist/m2-runtime/scripts/verify.sh --wait 30'
```

确认服务自启、容器镜像 ID 与记录一致、8767 返回有线待机、首页与容器内前端产物一致。部署时还会核对地图哈希。仅在需要撤销升级且有有效回滚点时执行下列命令，首次安装没有上一版。

```bash
ssh "$board" 'bash ~/projects/dist/m2-runtime/scripts/rollback.sh'
```

## 6. 运行（交给现场人员）

部署完成即进入待机，服务随开机自启（约 12 秒）。运行态操作只有现场能做：

1. 手机连小车热点，打开 `http://192.168.4.1:8767/`。
2. **拔掉网线**，否则联锁会使会话无法启动。
3. 页面点“启动操作会话”，选实时建图或存图，再做手动驾驶、自主探索或选点导航。
4. 停止任务、确认停稳、在任务页存图、结束会话，再接回网线回待机。

AI 在这一步只允许：读 `session` 接口、读板端日志、报告状态。不代点启动会话，不发运动指令。

## 7. 故障速查

| 现象 | 先查 | 常见原因 |
| --- | --- | --- |
| `fetch.sh --build` 失败 | `docker buildx version`、网络 | 缺 QEMU 模拟、基础镜像拉取失败、磁盘不足 |
| 下载后校验失败 | 同名 `.sha256` 文件 | 传输中断或版本不匹配，重新下载 |
| 服务 active 但页面打不开 | `journalctl --user -u rover-operator-base -n 50` | 镜像未 load（`--pull=never`）、`base_image_id.txt` 与本地镜像不符、`/dev/ttyS1` 不可写 |
| 服务 5 秒一次重启 | `journalctl --user -u rover-operator-base -n 30` | `run_m2_base.sh` 断言失败：缺 `motor_hw_config.json`、`maps`、相机节点、`camera_device.txt` |
| 页面能开但启动会话被拒 | `session` 接口的 `wired` | 网线仍插着（联锁），或上一次会话未结束 |
| 相机黑屏 | `camera_device.txt` 与 `ls /dev/video*` | 设备号插拔后变化，历史上是 `/dev/video73` |
| 地图列表为空 | `ls ~/projects/run-data/operator-web/maps` | 挂载目录被误删或权限组不符 |
| 运行包与镜像不匹配 | 核对两份校验文件 | 重新获取同一版本的四个文件 |

更细的服务语义、日志特征和目录结构见 [references/board-layout.md](references/board-layout.md)。

## 8. 报告格式

完成后按此结构回复：镜像来源（本地归档、下载或新构建）与镜像 ID → 预检结论 → 部署或回滚动作 → 验证四项结果 → 当前会话状态 → 需要现场确认的事项。不要把待机通过写成实车验收。
