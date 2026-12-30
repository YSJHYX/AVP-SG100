# AVP-SG100（VisionProTeleop / `sg100_teleop`）

用 Apple Vision Pro 遥操作 RM65-B 六轴机械臂 + SG100 灵巧手，并把头部 D455、腕部 D405 两路相机与机器人遥测按 30 Hz 录成 RAW v4 episode，供数据工程仓清洗、质检、导出成 LeRobot 数据集。本仓基于上游 [VisionProTeleop](https://github.com/Improbable-AI/VisionProTeleop)（`avp_stream` 流媒体库），在其上加了 `sg100_teleop` 包。

| 组成 | 位置 | 作用 |
|---|---|---|
| 本机数采工作台（网页） | `sg100_teleop/web_ui/` | 网页上配置工位、准备设备、每条 C → A 自动开录 → D 撤权并结束、回放保存或丢弃、重录、归位 |
| 原生 MuJoCo 控制窗口 | `sg100_teleop/sim/run_avp_arm_hand_sim.py` | 接收 AVP 跟踪、做臂 IK 与手部重定向、驱动真机并发布只读遥测（工作台后台跑的也是它） |
| 独立 Recorder | `sg100_teleop/data_collection/run_vla_raw_recorder.py` | 双终端流程里的数采端：采集相机与遥测、写 RAW episode、校验 |
| 标定工具 | `sg100_teleop/calibration/`、`sg100_teleop/camera/` | 人手（AVP）特征标定、头部相机初始参考图、深度诊断 |
| 手部与 G7 手套 | `sg100_teleop/run_hand_teleop.py`、`run_g7_takeover_check.py` | 只控制 SG100 的手部遥操（AVP 或 G7 输入）；G7 接管排练 |
| 仿真与资产工具 | `sg100_teleop/sim/`、`recording/`、`tools/`、`assets/` | MuJoCo 场景、USDZ 导出、SG100 探针、回放导出 |

三个仓库的关系：本仓负责**采集**（示教数据与 G7 接管的 RAW），`heymandex-vla-data-engineering` 负责 RAW → LeRobot 数据集，`biyivla-pi05-openpi` 负责推理与训练（它的真机客户端经 `--avp-root` 导入本仓的 `sg100_teleop`）。

本文件是本仓唯一的说明文档：操作流程在前半部分（第 1–8 节），系统工作原理与数据语义在后半部分（第 9–10 节）。其余保留的文档见第 15 节。上游 VisionProTeleop 的 README 保留在 git 历史里（`git show 20d8e20:README.md`），原先包内的运行者手册在 `git show 2e7c33c:sg100_teleop/README.md`。

## 目录

1. [安全状态](#1-安全状态) · 2. [运行环境与安装](#2-运行环境与安装) · 3. [工作目录与配置](#3-工作目录与配置) · 4. [入口一览](#4-入口一览) · 5. [本机数采工作台（网页）](#5-本机数采工作台网页) · 6. [原生双终端数采](#6-原生双终端数采) · 7. [标定](#7-标定) · 8. [其他入口](#8-其他入口) · 9. [系统工作原理](#9-系统工作原理) · 10. [数据：RAW、Curated 与 17 维合同](#10-数据rawcurated-与-17-维合同) · 11. [工位运动锁（同机运动仲裁）](#11-工位运动锁同机运动仲裁) · 12. [跨仓接口](#12-跨仓接口) · 13. [常见问题](#13-常见问题) · 14. [离线验证](#14-离线验证) · 15. [保留的其他文档](#15-保留的其他文档)

## 1. 安全状态

**有 real backend 不等于整手已验证，也不等于数据可直接训练。** 真机运行必须有人在物理急停旁，清空工作区，使用最低的安全 profile。`E` 键与网页的停止都是软件停止，不能替代物理急停。

| 项目 | 状态 | 含义 |
|---|---|---|
| RM65 real | 已有分阶段硬件验证证据 | 仍需现场急停、tool profile、围栏和初始位检查 |
| SG100 real | 仅 restricted 验证 | 不是整手生产就绪 |
| SG100 `F_fb`（MODE7 反馈映射） | 待验证 | MODE7 原始反馈还不能解释为 canonical qpos |
| `training_ready` | `False` | RAW episode 继续隔离（`RAW_CAPTURE_QUARANTINED`），不表示 Recorder 损坏 |
| 当前代码的手部 active 集合 | 全部 11 个关节 | `SG100RestrictedAVPBackend` 的默认列表；早期的单轴验证表（只开放 J6）不代表现在的默认行为 |

固定的规则：

- 手部位置命令的顺序：AVP desired canonical 11 维 → canonical 限位 clamp → 生效命令 → 单次 `F_cmd` → SDK user-degree 安全 clamp → `SetHandControl()`。有限的越界位置是 **clamp 而不是拒绝**；非有限值、反馈失效、mode 异常、跟踪突变等安全故障仍然 fail closed。驱动的主动输出限幅 `DEFAULT_OUTPUT_LIMIT = 1.5` 是输出限幅配置，不能直接等同于 1.5 A。
- `C` 是 AVP 相对锚点，不是机械零位，也不授予真机命令；`On` / `Off` 只控制数据 episode；`A` 是真机授权开关；`D` 只撤权；`E` 是 SG100 的软件锁存急停（第 6.7 节）。
- `F_fb` 验证前，真机 SG100 的 canonical qpos 与完整训练数据集不发布；扩大手部 allowlist 必须有对应的硬件验证证据。
- 不创建自动 `C`、自动 `A` 或自动真机运动的一键脚本。

## 2. 运行环境与安装

本仓有两套自己的 Python 环境，各有对应的依赖清单；它们都不需要 OpenPI 或 torch：

| 用途 | 环境配置文件 | Python（本机实测） | 说明 |
|---|---|---|---|
| 应用环境：工作台、控制窗口、Recorder、标定、手部遥操、树内测试 | `requirements.txt` | 3.14（3.14.6） | 68 个固定版本的包：mujoco、numpy、pyrealsense2、Flask、grpcio、`avp_stream`、`robotic-arm`（RealMan API2）等 |
| USDZ 环境，只用于 MuJoCo MJCF → USDZ 导出及其测试 | `requirements-usdz.txt` | 3.12（3.12.3） | `mujoco-usd-converter`、`usd-exchange`、`trimesh` 等；应用环境不装 USD 包 |
| 推理与训练 | OpenPI 仓的 `pyproject.toml` + `uv.lock` | 3.11 | 见 `biyivla-pi05-openpi` 的 README |
| 数据处理 | 数据工程仓的 `pyproject.toml` + `uv.lock` | 3.12 | 见 `heymandex-vla-data-engineering` 的 README；它的 `avp_python` 就用本仓的应用环境 |

两份清单都是 2026-12-23 从本机正在使用的环境导出的固定版本（`pip freeze`，不含 pip / setuptools 自身），并在树外新建的环境里用 `pip install -r` 实测装通过：应用环境得到的 68 个包与工作环境逐一相同，USDZ 环境的包集合与此前提交在仓库里的那份 `.venv_usdz` 逐一相同。两套环境都不进 git（`.gitignore` 忽略 `.venv/` 与 `.venv_usdz/`）。

### 2.1 应用环境

```bash
python3.14 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -c "import mujoco, numpy, pyrealsense2; print('environment OK')"
```

- 在仓库根目录执行，环境放在仓库根目录的 `.venv`（树内的 USDZ 合同测试按这个路径找应用环境）。Python 3.14 本机来自 miniconda（3.14.6）；没有的话用 `uv python install 3.14` 或任一 Python 3.14 解释器代替 `python3.14`。
- **所有命令都从仓库根目录运行**：当前目录在模块路径最前面，`sg100_teleop` 与 `avp_stream` 直接取自工作树，不需要 `pip install -e .`。
- 系统依赖：MuJoCo viewer 需要 EGL / GLFW 等图形库（无头环境的离线渲染脚本默认 `MUJOCO_GL=egl`）；`pyrealsense2` 需要 librealsense2 的 udev 规则与 USB 3 连接，`rs-enumerate-devices` 命令来自 librealsense2 的安装（不在 PATH 时先查 `command -v rs-enumerate-devices`，不要为此重装 SDK）。
- SG100 SDK（`SG100_SDK_Publish`：头文件、Linux x86_64 动态库、`joint_angle_map_v3.0.json`）用环境变量 `SG100_SDK_DIR` 或参数 `--hand-sdk-dir` 指明；G7 手套 SDK 用 `G7_SDK_DIR` 或 `--glove-sdk-dir`（默认 `~/G7_sdk_1.2.8.7_linux_x86_64`）。串口权限用 `dialout` 用户组授予（`sudo usermod -aG dialout "$USER"`，重新登录后生效），不要长期用 `sudo` 运行。
- 站点包里的 `avp_stream==2.51` 是上游要求的 Python 库版本（App Store 版 Tracking Streamer 要求高于 2.50）。从仓库根目录运行时实际导入的是仓库自带的 `avp_stream/` 源码，站点包只在别的工作目录下生效。
- `setup.py` 是另一条安装路线：`pip install -e .` 把仓库的 `avp_stream`（版本号 2.50）与依赖装成可编辑包，并生成 `avp`、`setup-avp-wired`、`sg100-hand-teleop` 三个命令，依赖不锁版本。本机的工作环境不是这样装的；本文的命令都用 `python -m …`，不依赖这些命令。
- 机器人电脑上现成的 conda 环境 `avp_sg100`（`conda activate avp_sg100`）同样能跑本文的全部命令，版本以那台机器为准。

本机实例（应用环境在 `/data/projects/VisionProTeleop/.venv`）：

```bash
cd /data/projects/g7-offline
/data/projects/VisionProTeleop/.venv/bin/python -c "import mujoco, numpy, pyrealsense2; print('environment OK')"
```

### 2.2 USDZ 环境

```bash
python3.12 -m venv .venv_usdz
.venv_usdz/bin/python -m pip install --upgrade pip
.venv_usdz/bin/python -m pip install -r requirements-usdz.txt
.venv_usdz/bin/python -m pytest -p no:cacheprovider sg100_teleop/tests/test_avp_mujoco_usdz_contract.py -q
```

`sg100_teleop/tools/export_avp_mujoco_usdz.py`、`sg100_teleop/recording/generate_usdz_transform_table.py` 和两个 USDZ 合同测试按 `.venv_usdz/bin/python` 这个路径找解释器，所以克隆后按上面的命令在仓库根目录建一次。这个目录不进 git。

### 2.3 Vision Pro 端

Vision Pro 上安装 Tracking Streamer（源码在 `Tracking Streamer/`，安装步骤见 `docs/how_to_install.md`），与工作站同一局域网。App Store 版本的 Tracking Streamer 要求 Python 库 `avp_stream` 高于 2.50。App 界面显示的 IP 就是各命令的 `--ip`（示例里的 IP 都要替换成实际值）；远程（房间码）模式见上游文档。

## 3. 工作目录与配置

| 路径 | 内容 | 备注 |
|---|---|---|
| `recording/` | 运行时产生的全部数据与日志 | 整个目录被 git 忽略；不存在时由程序创建 |
| `recording/ui/station.json` | 工作台的工位配置 | 切换标定文件时立即保存选择，点“准备设备”时保存全部设置。文件不存在时用默认值 |
| `recording/ui/demo-station.json` | `--demo` 的工位配置 | 演示数据默认写到 `recording/ui-demo/vla_raw` |
| `recording/vla_raw/` | 正式 RAW（默认输出目录） | `episode_XXXXXX.npz` + `episode_XXXXXX_media/` |
| `recording/vla_curated/` | 清洗后的 Curated（`build_curated_episode.py` 的默认输出目录） | `episode_XXXXXX/`，见第 10.6 节 |
| `recording/ui/sessions/<会话id>/control.log` | 工作台的控制端日志与 IPC | 另有 `recording/ui/workstation.lock` |
| `recording/<YYYYMMDD_HHMMSS>/` | 控制程序自己的诊断会话：`metadata.json`、`real_hardware_errors.jsonl`、`mujoco_recording.npz`、`arm_joint_comparison.jsonl` | 排查安全停止与跟踪异常用，不是正式 VLA RAW |
| `recording/head_camera_reference/` | 头部相机初始参考图（原图、反色图、相机信息 JSON） | 第 7.5 节 |
| `recording/hand_<时间>/`、`recording/g7_takeover_check_<时间>/` | 手部遥操与 G7 排练的日志 | `--log-dir` 可改 |

`station.json` 的字段（工位设置页；`instruction` 与 `output_dir` 不能为空，`origin_position` 为布尔值）：

| 字段 | 作用 |
|---|---|
| `avp_ip` | Apple Vision Pro 的 IP（控制进程的 `--ip`） |
| `calibration_file` | `sg100_teleop/config/` 下的 AVP 右手标定文件名，旧配置默认使用 `avp_right_calibration.yaml` |
| `arm_ip` | RM65 控制器 IP |
| `hand_port` | SG100 串口 |
| `head_serial`、`wrist_serial` | D455、D405 序列号（两台不能相同；机型会被核对） |
| `hand_sdk_dir` | SG100 SDK 目录（可选） |
| `instruction` | 本批数据的任务指令（每条 episode 冻结） |
| `output_dir` | RAW 根目录；相对路径按仓库根解析 |
| `origin_position` | “准备设备”时是否先让手与臂回初始位 |

`sg100_teleop/config/` 下的配置文件：`avp_right_calibration.yaml`（人手特征标定，第 7.1 节）、`avp_to_tcp_identity.yaml`（AVP 腕到 TCP 的坐标配置；文件自带说明是**未标定的开发默认值**）、`sg100_hardware_map.yaml`（软件关节 ↔ SDK 关节的映射，驱动边界的权威文件）、`sg100_joint_semantics.yaml`（关节语义、形态用限位与 canonical 关节顺序）。

环境变量：`SG100_SDK_DIR`、`G7_SDK_DIR`、`MUJOCO_GL`（离线渲染脚本默认 `egl`）、`DISPLAY` / `WAYLAND_DISPLAY`（参考图预览窗口）。

## 4. 入口一览

| 入口 | 命令 | 录制由谁控制 | 用在哪 |
|---|---|---|---|
| 本机数采工作台 | `python -m sg100_teleop.web_ui` | **A 使能成功后自动开录，D 立即撤权并结束** | 日常数采（推荐） |
| 离线演示 | `python -m sg100_teleop.web_ui --demo` | 同上，合成 RGB 与模拟遥测 | 熟悉交互、验证保存流程；不接硬件 |
| 原生双终端 | 控制窗口 `run_avp_arm_hand_sim` + 终端 Recorder | **A / D 不碰录制**，由 Recorder 的 On / Off / I 控制 | 诊断、保留原生 MuJoCo 窗口的现场流程 |
| 独立 Recorder | `python -m sg100_teleop.data_collection.run_vla_raw_recorder` | 自己（On / Off / I / Y / N / Reset） | 双终端流程的数采端，或 camera-only 采图 |
| 手部遥操 | `python -m sg100_teleop.run_hand_teleop` | 不录制 | 只驱动 SG100（AVP 或 G7 输入），不接 RM65 |
| G7 接管排练 | `python -m sg100_teleop.run_g7_takeover_check` | 不产生训练数据 | 在实物上检查 G7 → 标定 → 闭合量 → SG100 这条链 |
| 仿真 | `python -m sg100_teleop.sim.run_avp_arm_hand_sim --arm-backend sim --hand-backend sim` | — | 不动真机地验证 AVP、IK 与重定向 |
| 标定 | `python -m sg100_teleop.calibration.calibrate_avp_hand` | — | 第 7 节 |

两种数采流程只差一处语义：工作台的 A 自动开录、D 自动结束；原生窗口的 A 只是运动授权、D 只是撤权，录制完全交给 Recorder。

## 5. 本机数采工作台（网页）

### 5.1 启动

在仓库根目录、应用环境里：

```bash
cd /data/projects/g7-offline
/data/projects/VisionProTeleop/.venv/bin/python -m sg100_teleop.web_ui --config recording/ui/station.json --port 8090
```

浏览器打开 `http://127.0.0.1:8090/`。只看交互、验证录制与保存流程时用离线演示（不连接任何硬件）：

```bash
/data/projects/VisionProTeleop/.venv/bin/python -m sg100_teleop.web_ui --demo --port 8090
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--demo` | 关 | 离线演示：合成 RGB 与模拟遥测，默认配置 `recording/ui/demo-station.json`，数据写 `recording/ui-demo/vla_raw`，NPZ 标 `capture_source=offline_demo`、`dataset_status=OFFLINE_DEMO_NOT_TRAINING`；演示不能用正式 RAW 目录 |
| `--port` | `8090` | 网页端口 |
| `--config` | 演示为 `recording/ui/demo-station.json`，否则 `recording/ui/station.json` | 工位配置文件；不存在时取默认值，保存设置时创建 |
| `--demo-interlock` | 无 | 演示专用的独立模拟工位仲裁目录（只能用于 `--demo`，且不能是真工位的路径） |

打开页面不会连接机器人；点“准备设备”才启动相机与控制进程。网页服务只监听 `127.0.0.1`。

### 5.2 首次配置

1. 在“工位设置 → 设备与保存位置 → AVP 右手标定文件”选择当前操作者的文件。选择后自动保存，不会启动设备。核对任务指令、AVP IP、RM65 IP、SG100 串口、D455 / D405 序列号，SDK 不在默认位置时填 SDK 目录。点“准备设备”，其余设置自动保存到 `station.json`。
2. 勾选“启动时执行回初始位”时，这一步会先让手到初始姿态、机械臂回配置的初始关节位置——**这段运动早于 C / A**，启动前确认工作区。
3. 等控制端就绪、双路 RGB 与遥测正常。

### 5.3 每条数据的主流程

```text
C 重新标定 → A 使能（成功后自动开录）→ 执行任务并归位 → D 立即撤权并结束 → 回放，保存或丢弃 → 归位并准备下一条
```

1. **每条都按 C 重新标定**：保持中立姿态，等新锚点建立（第 7.2 节）。录制中与待确认期间 C 是锁定的，避免把坐标重建写进同一条数据。
2. 确认场景安全后按 **A**。臂、手使能成功后**自动开始录制**，看到录制状态再开始示教，不需要再点“开始录制”。
3. 完成任务并把机器人带回任务初始位后按 **D**。系统立即请求撤权，默认保留 0.75 秒稳定画面，再结束录制、写盘并校验。D 本身不发归位指令。
4. 用同步帧滑块或播放按钮检查两路录像；选择是否标记 DAgger；保存或丢弃。质量报告为 FAIL 的候选，网页拒绝保存为合格采集。
5. 下一条之前点“归位并准备下一条”（第 5.6 节）。
6. 本轮结束后点“关闭本轮设备”；正在录制或等待确认时要先处理当前片段。

停止未获得控制端确认时，网页会明确报告，不能据此认定机器人已停稳。网页停止不是物理急停。

### 5.4 重录（I）

同一条重录：点“仅停止运动” → 确认机器人停止 → 人工复原场景、人手与工具退出相机画面并等稳定 → 按 **I**（或“丢弃当前片段并重录”）→ 重新启用遥操后继续任务。

- 只删除当前未保存的片段；连接、任务指令、候选编号都保持，新片段自动开始并标记 `failure_recovery`（失败后恢复的数据）。
- D 会结束本条并进入回放，之后不能再按 I。跟踪失效或确实需要重建锚点时：D → 丢弃本条 → C → A。
- “跟踪或锚点已失效”“请先停止遥操、复原场景并退出相机画面”这类提示是保护：不满足条件时不接受重录。

### 5.5 分开的操作（备选）

| 按钮 / 键 | 作用 |
|---|---|
| C / “重新标定” | 请求中立锚点；等待完成 |
| 仅启用遥操 / A（未走自动开录时） | 只使能，不开录；之后点“开始录制” |
| 仅停止运动 | 只撤权，**录制继续** |
| 仅停止录制 | 结束录制，**运动授权保留** |
| 结束本条 | 先撤权再结束 |
| 停止并结束本条 / D | 立即撤权并结束；刷新写入期间仍可用 |

### 5.6 归位并准备下一条

每条保存或丢弃后点“归位并准备下一条”，不必关闭再重新准备设备。流程：当前数据已处理 → 撤销遥操授权 → 手部初始指令、机械臂预设归位（初始关节姿态、25% 规划速度，非阻塞移动）→ 反馈确认到位 → 提示中立姿态 → 点“确认中立并建立锚点”（或 C）→ 新的有效 AVP 帧完成锚点 → 等待按 A。归位本身不会自动启用或开录。

- **归位按钮会执行实际运动**：先放下物体，确认预设归位路径畅通。
- 到位要求新的有效关节反馈：各轴距目标不超过 1°、反馈速度不超过 0.05 rad/s、连续稳定至少 0.2 秒；30 秒超时、控制器错误或反馈丢失会停止归位并报告失败。界面区分“机械臂反馈已到位”与“手部初始指令已发送”——手部 `F_fb` 未验证，发送成功不是手部物理到位的证明。
- 归位中不接受启用、录制、切换手部模式或 C。“停止并结束本条” / D 可中止；中止后要重新建立锚点才能启用。归位或新锚点失败不会重新使能，也不会保存、丢弃或覆盖已有 episode。

### 5.7 DAgger 初始姿态

从一次推理的结束姿态开始采纠正数据时：设备就绪后点“选取dagger初始姿态”，选一个 `emergency_stop_simulated.json`（schema v1：`arm_joint_angles_rad` 6 维、`hand_joint_angles_rad` 11 维、`*_joint_names`、`unit=rad`、`angle_type=absolute_joint_position`）。

- 上传后立即按现有归位流程移动到该姿态（停止遥操 → 手部位置指令 → 机械臂 25% 规划速度移动 → 反馈到位检查）。到位后保持中立，按 C 重新标定，再按 A 使能并开录。
- 从该姿态开始的第一条录制自动标为 DAgger（待确认页已勾选、不能取消），期间按 I 重录保留 DAgger 并追加 `failure_recovery`；保存或丢弃后不带入下一条。普通“归位并准备下一条”会取消尚未开始的 DAgger 任务。
- JSON 最大 12 KiB；格式、维数、关节名、有限数值与当前真机关节限位都会检查，超限时报告关节名并拒绝整组姿态，不会静默裁剪后发送。录制或待确认期间不能导入其他姿态。参考文件是模拟示例，不能直接作为真机目标。

`--demo` 工作台另有“从当前状态接管并录制”：只在模拟场景里走一遍原地接管（两个模拟纠正按钮各产生一个观测与一个人工指定的动作）；真机入口保持锁定。G7 手套的手部接管录制由 OpenPI 仓的推理控制台执行，见该仓 README。

### 5.8 手部模式与快捷键

| 输入 | 功能 |
|---|---|
| 1 / FREE | 自由模式 |
| 2 / HAND | 手形模式（锁定 `index_j1`、`little_j1`） |
| 3 / CLAW | 夹爪模式 |
| 4 / SCRIPT | 脚本控制（J 闭合、K 保持、L 张开） |
| 5 / PINCH | 捏取模式 |
| 6 / TWO_FINGER | Biyi 原有联动模式 |
| C | 每条重新标定并建立锚点 |
| A | 使能；网页使能成功后开录，录制中恢复遥操不新建片段 |
| D | 立即撤权并结束本条，也可取消等待中的使能 |
| I | 丢弃未保存片段并立即重录 |

数字键与页面按钮进入同一控制线程。在文本框里输入任务指令、IP、序列号时，网页不响应这些快捷键。各模式对应的关节目标见第 9.3 节。

### 5.9 D / I 之后恢复遥操

D 会让手部进入无驱动力的 MODE_NULL。再按 A 时，控制端先用最后已接受的 SDK 目标发送零输出 MODE7 恢复帧，等到该请求之后的新有效 MODE7 回调，再启用机械臂与手；等待期间页面显示“正在恢复手部 MODE7”，双方不运动，0.5 秒内无法确认、反馈异常或故障时双方保持停止。D 可取消等待中的使能；单侧执行过程中安全停止会同时停止另一侧。

### 5.10 预览、参考图与质量显示

- 两路预览复用 Recorder 的相机，不再次打开 USB 相机；预览最多按 12 fps 编码 JPEG 且只保留每路最新帧，正式采集仍是 30 Hz，录制图像质量与时间戳不受预览影响。界面标出采集帧率与当前帧龄；相机 READY 必须有新鲜画面。
- “设为初始参考”保存当前头部画面；勾选叠加并调整透明度，用来把场景恢复到初始状态。叠加只在网页显示，训练图像仍是原始相机 RGB。
- “已保存 RAW”与“可直接训练”分别显示：网页不改写真实数据的训练资格。

### 5.11 页面路由与进程

页面 `GET /`；静态 `/static/workbench.css`、`/static/workbench.js`、`/static/company-icon.svg`（页面图标）、`/static/company-logo.png`（公司 Logo）。接口：`GET /api/status`、`/stream/<role>`（`head`、`right_wrist` 的 MJPEG）、`/api/media/<episode>/<role>/<帧号>.jpg`、`/api/reference.jpg`；`POST /api/action`（`calibrate`、`arm`、`arm_record`、`disarm`、`begin`、`off`、`restart`、`finish`、`confirm`、`configure`、`start`、`close`、`mode`、`script`、`return_home`、`reference`、`takeover*`）、`POST /api/dagger-pose`。只接受回环地址的同源请求，并带页面的工作台令牌。

Recorder、相机、预览由网页后台单一实例持有；控制端是独立子进程（保留原生窗口）。网页刷新或关闭标签页保留后台会话；后台服务退出时先请求停止，控制子进程检测到父进程退出会走设备清理流程。网页退出不会强制保存尚未确认的数据。

## 6. 原生双终端数采

两个独立进程：控制端（AVP 跟踪 → 臂 IK 与手部重定向 → 驱动真机 → 发布只读遥测）与数采端（相机 + 遥测 → 30 Hz RAW）。数采端不连接也不控制机器人。

### 6.1 启动前检查

- 设备：Vision Pro（运行 Tracking Streamer）、RM65-B（控制器 `192.168.1.18:8080`）、SG100（`/dev/ttyUSB0`，1,000,000 波特率）、D455、D405、可触达的物理急停、足够的磁盘。
- 环境与序列号：

```bash
python -c "import mujoco, numpy, pyrealsense2; print('environment OK')"
rs-enumerate-devices -s                 # 记录 D455、D405 的实际序列号
ls -l /dev/serial/by-id/                # 确认 SG100 串口
ping -c 2 192.168.1.18                  # RM65 可达
```

- 人工确认：机械臂、手和相机安装牢固；SG100 已装上时用 `--arm-tool-profile sg100_attached`；工作区无人、线缆不会被拉扯；任务物体在预定初始位置；本机已预置为运动工位（第 11 节）。

### 6.2 终端 1：Recorder

建议先启动 Recorder，让相机与 UDP 接收端先进入等待。把序列号与任务指令换成实际值：

```bash
python -m sg100_teleop.data_collection.run_vla_raw_recorder \
  --telemetry 127.0.0.1:5560 \
  --required-cameras head,right_wrist \
  --camera-modalities rgb \
  --head-serial <D455_SERIAL> --wrist-serial <D405_SERIAL> \
  --instruction "<任务指令，如 Place the motor support bracket into the fixture.>" \
  --output-dir recording/vla_raw --hz 30
```

启动成功后依次出现 `HEAD D455: READY`、`WRIST D405: READY`、`Robot telemetry: WAITING`、`STATE: READY`、`READY (输入 On):`。需要保留深度时显式加 `--camera-modalities rgb,depth`（对齐到彩色图的 Z16 PNG，会明显增加 USB、CPU、磁盘与写入压力）。

### 6.3 终端 2：控制与遥测

```bash
python -m sg100_teleop.sim.run_avp_arm_hand_sim \
  --calibration sg100_teleop/config/avp_right_calibration.yaml \
  --usdz sg100_teleop/assets/rm65_sg100/usdz/rm65_sg100_realworld_teleop_compat.usdz \
  --wrist-roll-ik --arm-backend real --arm-ip 192.168.1.18 \
  --arm-safety-profile 10 --arm-tool-profile sg100_attached \
  --hand-backend real --hand-port /dev/ttyUSB0 --origin_position true \
  --telemetry-publish 127.0.0.1:5560 --telemetry-publish-hz 100 \
  --verbose --ip <AVP_IP>
```

- `--origin_position` 默认 `true`：双真机连接成功后先设置机械手初始姿态，再让机械臂回配置的初始关节位置，启动前确认路径与工作区安全；`--origin_position false` 同时跳过两者（也写作 `--origin-position`），不是断电或主控释放，后续仍需 C → A。
- `--telemetry-publish` 是正式 VLA 数采的必需参数，地址与端口必须和 Recorder 完全一致。`--arm-joint-compare` 只增加 2 Hz 的只读诊断日志。
- `arm_not_moving` 自动停止默认关闭，但反馈超时、目标超时、控制器故障与大跟随误差保护仍然有效；手部首条有效命令不做单周期变化检查，仍受 1 rad 跟踪突变保护与 4 rad/s 速度限制。
- 正式数采时不要临时改变 `attach`、关节映射、滤波、follow 模式或安全参数。
- 这个入口共 59 个参数（IK 模式、滤波、限速、遥测、真机后端等），`python -m sg100_teleop.sim.run_avp_arm_hand_sim --help` 列出全部；常用项：`--ip`（必填）、`--port`（50051）、`--calibration`、`--usdz`、`--lock-tcp-rotation` / `--position-only-ik` / `--forearm-axis-ik` / `--wrist-roll-ik`（四选一）、`--arm-backend sim|real`、`--hand-backend sim|real|mock`、`--hand-sdk-dir`、`--arm-ip` / `--arm-port`（8080）、`--hand-port` / `--hand-baudrate`（1,000,000）、`--arm-follow low|filter|high`、`--arm-safety-profile 10|25|50`、`--arm-tool-profile flange_only|sg100_attached`、`--viewer-hz`、`--connection-timeout`（30 秒）。

### 6.4 单条 episode

```text
C → 等待稳定 → A → 确认任务初始状态 → On → 执行任务 → D → 等待稳定 → Off → Y / N / Reset
```

1. **C 建立锚点**：戴上 Vision Pro，确认手部骨架与手腕跟踪连续，机器人与任务物体在预定初始状态；手腕与手势保持稳定，在 MuJoCo 窗口按 C，等待锚点建立成功，再保持 1～2 秒。C 只是相对遥操作的锚点，不是机械零位，也不会让真机回零。
2. **A 授权**：再次确认现场安全后在 MuJoCo 窗口按 A。A 只负责真机运动授权，**不会启动 Recorder**。
3. 确认机械臂、手与任务物体处于正式任务初始状态，在 Recorder 终端输入 `On`，看到 `RECORDING`、`candidate episode index: …`、`language (frozen): …`。`On` 冻结本条的语言指令；一条 episode 只执行指令描述的一次完整任务。
4. **执行任务**：平缓执行；保持头部与手在 Vision Pro 可跟踪范围内；不按 C；不移动相机、底座或任务台。跟踪丢失、异常噪声、碰撞趋势或姿态异常时立即按 D，必要时用物理急停。
5. 需要放弃当前片段时用 **I**（第 6.5 节）。
6. **D 撤权**：任务完成后按 D，确认机械臂与手已退出使能，保持最终状态 0.5～1 秒。
7. **Off**：Recorder 停止产生新帧、刷新写入队列、输出质量报告，进入 `Keep this episode? [Y/N/Reset]:`。检查通过输入 `Y` 保存；任务失败、碰撞、跟踪长时间中断、图像或遥测异常、writer drop / error 时输入 `N` 丢弃；`Reset` 丢弃并清空相机 / 遥测环形缓存（保持相机连接）。`Y` 之后再回答是否为 DAgger 数据：`d/D` 是，回车或 `N/n` 否。
8. 不要在 `RECORDING` 状态直接 Ctrl-C：中断会丢弃尚未确认的 pending episode。

**On / Off 不得与其他事件混淆**：`C` 不是录制开始，`A` 不是录制开始，`D` 不是录制结束，`E` 不是正常录制结束；只有 `On`（被状态机接受）开始 episode，只有 `Off` 正常停止 episode。正式录制期间不要再按 C（坐标重建不应进入正式任务轨迹）；若在 C / A 之前就输入了 `On`，D2 清洗会按 action / telemetry 有效性裁掉缺少完整 17 维 action 证据的准备段。

### 6.5 按键速查

| 输入 | 位置 | 含义 |
|---|---|---|
| `C` | MuJoCo 窗口 | 建立或重建 AVP 相对锚点（下一帧 NEW + VALID 右手帧）；录制中被拒绝 |
| `A` | MuJoCo 窗口 | 真机 ARM / DISARM 切换（`E` 锁存时无法使能） |
| `D` | MuJoCo 窗口 | 只撤销真机授权（SG100 被动保持、RM65 慢停），不会重新使能；按两次仍是撤权 |
| `E` | MuJoCo 窗口 | SG100 软件急停锁存 + MODE_NULL，需重启程序才能恢复；不是 RM65 急停 |
| `1`–`6`、`J` / `K` / `L` | MuJoCo 窗口 | 抓握模式（同第 5.8 节）；SCRIPT 模式下闭合 / 保持 / 张开 |
| `On` | Recorder 终端 | 开始 episode，不控制机器人 |
| `I` / `i` | Recorder 终端，仅录制中 | 单键、无需回车：丢弃当前未保存片段并立即重录，编号不增加 |
| `Off` | Recorder 终端 | 停止、flush 并验证 episode |
| `Y` / `N` / `Reset` | Recorder 终端 | 保存 / 丢弃 / 丢弃并清空采集缓存 |

**I 重录**：先按现场安全流程用 D 撤权并确认停止，人工复原场景、人手与工具完全退出相机视野并等稳定，再在 Recorder 终端短按 I；终端打印 `[RECORDING RESTARTED]`，新片段自动标记 `failure_recovery` 并继续录制；确认安全后按 A 重新执行这一条完整任务。I 不控制机器人，旧片段不能恢复，已用 Y 保存的 episode 不受影响。

### 6.6 一轮多条数据

1. 先完成一次不保存的短流程，验证机器人、相机和遥测。
2. 固定任务指令、相机位置、机器人初始姿态与物体初始位置。
3. 完成 C / A 准备并确认任务初始状态后，每条输入 `On`，只执行一次完整任务。
4. 每条结束后检查报告，再决定 `Y` 或 `N`；保存后用 inspector 检查。
5. 下一条开始前恢复相同的初始状态。同一批数据里不要临时改变滤波、安全参数、相机模态或坐标映射。
6. 批次结束时先 `D`，再退出 Recorder 与控制程序；备份整个 `recording/vla_raw` 目录以及对应的控制诊断会话目录。

每条 episode 的检查清单：`C` 后跟踪稳定 → 确认安全后按 `A`，控制链与任务初始状态都已准备好 → `On` → 完整执行一次任务 → （需要时 D、复原、I）→ `D` 撤权 → 保留最终稳定状态 → `Off` → 检查报告后 `Y` / `N` → 保存后运行 inspector → 恢复下一条的初始状态。

### 6.7 保留键（Reserved Safety / Control Keys）

`C` / `A` / `D` / `E` 属于现有的遥操作授权与安全合同，语义固定：

- `C`：AVP 相对锚点 / 重建锚点（标定）；
- `A`：真机 ARM / DISARM 切换（`E` 锁存时无法使能）；
- `D`：**只撤权**，不是切换；连按两次仍是撤权，只有 `A` 能重新使能；
- `E`：SG100 软件急停锁存；`D` / `A` 都不能清除 `E`。

后续任何新功能（包括抓握模式切换）**禁止复用这四个键**，也禁止改变它们的语义。在网页工作台里 A 多做了“使能成功后开录”、D 多做了“撤权后结束本条”（第 5 节），原生窗口里这两个键不碰录制。

### 6.8 长会话运行与资源

- 实时遥操作不保留未使用的 AVP 全量跟踪历史（最新帧、校准、映射与控制接口不变）；需要完整跟踪历史的离线脚本用 `VisionProStreamer(record=True)`。RM65 运行器只在 `--collect-arm-hand-data` 开启时保留已发送命令事件。
- MuJoCo 状态与内置因果 collector 用会话目录里的磁盘暂存文件，不随会话时长占用越来越多的内存；结束时仍生成完整的 NPZ、JSONL 与 manifest，不截断样本、不改时间戳与关节域。要为录制目录留足磁盘空间；临时文件不是可恢复的正式录制。
- 本地 viewer 默认每秒最多同步 60 次（`--viewer-hz`），物理步长、跟踪频率与控制频率各自独立；`--stream-hz` 同时用于快照更新与 AVP 状态发送。发送只保留一个待处理状态，WebRTC 缓冲超过 1 MiB 时跳过旧的可视化快照——机器人命令与录制样本不经过这条丢帧路径。
- 首次连接的每个等待阶段默认最多 30 秒（`--connection-timeout 120` 可延长）；房间码模式的运行期重连在后台进行，`get_latest()` 不等待网络，既有的帧新鲜度检查继续处理陈旧数据。
- 真机错误日志由后台线程写入并同步磁盘。磁盘长时间阻塞导致队列溢出时，统计丢弃条数并尽可能在文件尾写入 `DIAGNOSTIC_LOG_INCOMPLETE`，退出时报告日志未完整保存；诊断队列不会拖住机器人控制线程。
- 这些行为不改变启动位姿、增益、限位、C / A / D / E 的含义与现有安全门。原生 SDK 或显示驱动内部的阻塞仍需现场观测，不能靠强行取消正在运行的原始调用来保证控制安全。

## 7. 标定

标定分三层，不要混在一起：**(1) 人手特征标定文件**——每个操作者 / 每台设备做一次，把 AVP 的原始手部特征归一化；**(2) 每条数据的 C**——在标定文件之上建立当条的相对锚点；**(3) 设备侧配置**——G7 手套的 SDK 手型文件、AVP 腕到 TCP 的坐标配置、相机参考图。

### 7.1 人手特征标定（AVP，10 个姿态）

`sg100_teleop/calibration/calibrate_avp_hand.py` 连接 Vision Pro，引导操作者依次做 10 个手部姿态，每个姿态采样一段时间，取原始特征的中位数作为端点，生成手部校准 YAML。重定向把每个特征的原始值按“中立 → 0、动作 → 1”归一化，所以这份文件决定中立与满量程对应的手型；换了操作者、Vision Pro 或手部跟踪明显漂移时重做。

```bash
python -m sg100_teleop.calibration.calibrate_avp_hand \
  --ip <AVP_IP> \
  --output sg100_teleop/config/avp_right_calibration.yaml
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--ip` | 必填 | Apple Vision Pro 的 IP |
| `--hand` | `right` | 当前已验证的 SG100 形态只支持右手 |
| `--duration` | `1.5` | 每个姿态的采样时长（秒） |
| `--hz` | `60` | 跟踪采样频率 |
| `--countdown` | `2` | 每个姿态采样前的倒计时（秒） |
| `--output` | `sg100_teleop/config/avp_right_calibration.yaml` | 输出的校准 YAML |
| `--verbose` | 关 | 显示 AVP 跟踪库的详细日志 |

操作步骤：

1. 戴上 Vision Pro 并打开 Tracking Streamer，运行上面的命令，手完整保持在跟踪视野内。
2. 每个姿态终端先给出动作说明，准备好后**按回车**，倒计时后自动采样；用舒适、可重复的动作端点，**不要强迫手达到生理极限**，采样期间保持姿势稳定。
3. 10 个姿态：

| 顺序 | 姿态 | 动作 | 标定的特征 |
|---|---|---|---|
| 1 | `neutral` | 右手自然放松、手掌张开；食指、中指、小指自然微弯，不刻意伸直也不握拳；拇指自然放置 | 所有特征的中立端点 |
| 2 | `thumb_opposition` | 其他手指放松，拇指向掌心内侧移动，尽量靠近小指根部；不明显弯腕 | `thumb_opposition` |
| 3 | `thumb_abduction` | 手掌与其他手指稳定，拇指从手掌向外侧充分张开；不转腕 | `thumb_abduction` |
| 4 | `thumb_distal_negative` | 只伸展拇指末端（IP）关节，拇指根部、对掌与外展姿态尽量不动；与中立明显不同 | `thumb_distal` 的负端点 |
| 5 | `thumb_distal_positive` | 只弯曲拇指末端关节使指尖朝掌心收拢；其余不动、不过度对掌 | `thumb_distal` 的正端点 |
| 6 | `index_adduction_negative` | 食指伸直，只在根部关节做侧向运动，向拇指方向张开；不弯 MCP / PIP / DIP | `index_adduction` 的负端点 |
| 7 | `index_adduction_positive` | 同上，食指向中指方向靠拢 | `index_adduction` 的正端点 |
| 8 | `finger_flexion` | 手掌稳定，同时弯曲食指、中指、小指的主要屈曲关节，自然抓握方向，不强调末端关节、不握到极限 | `index_flexion`、`middle_flexion`、`little_flexion` 的动作端点 |
| 9 | `finger_distal_flexion` | MCP 尽量不动，主要弯曲三根手指的末节关节朝掌心收拢；PIP 允许少量联动，不整指握拳 | `index_distal`、`middle_distal`、`little_distal` 的动作端点 |
| 10 | `little_outward` | 小指向手掌外侧充分张开，尽量不屈曲，只做侧向外展 | `little_outward` |

4. 采样完成后终端打印“双向端点诊断”，对 `thumb_distal` 与 `index_adduction` 两个双向特征逐项检查：
   - 两个端点与中立姿态的中位数至少相差 0.02 rad（约 1.1°）——幅度太小、端点仍接近放松姿态的不通过；
   - 端点与中立的差至少是两个姿态中较大者噪声（MAD × 1.4826）的 5 倍——与采样抖动同量级的不通过；
   - 两个语义方向必须落在中立的两侧。
5. 不通过时进入定向重采：只重采 `neutral` 与失败特征对应的两个姿态（最多 3 次），重采会替换旧的中位数而不是混在一起。连续 3 次仍失败则报错退出，**不生成也不覆盖校准文件**，按终端给出的原因检查动作方向与幅度后重跑。
6. 每个姿态的有效跟踪帧必须不少于 `max(20, duration × hz × 0.5)`（默认 45 帧），否则报错——检查手是否完整进入视野后重新校准。
7. 成功后打印“校准文件已保存至”。生成的 YAML（`schema_version: 3`）含 `metadata`（时间、设备、采样设置、每个姿态的样本数）、`unidirectional`（`thumb_opposition`、`thumb_abduction`、`index_flexion`、`middle_flexion`、`little_outward`、`little_flexion`、`index_distal`、`middle_distal`、`little_distal`，各有 `neutral` / `active`）与 `bidirectional`（`thumb_distal`、`index_adduction`，各有 `negative` / `neutral` / `positive`）。

这份文件怎么被用到：

- 每位操作者可以用不同的文件名，例如 `--output sg100_teleop/config/avp_right_calibration_zhang.yaml`。打开或刷新工作台时，下拉框会列出该目录下通过校验的 AVP 右手标定文件（`.yaml` 或 `.yml`，元数据中 `device=apple_vision_pro` 且 `hand=right`）。
- 换人时先“关闭本轮设备”，再从“工位设置”切换文件。工作台会记住选择，并在下次“准备设备”时传给控制进程。原文件被删除或失效时，请重新选择，工作台不会自动改用其他文件。
- 原生控制窗口和手部遥操仍通过 `--calibration <YAML>` 指定文件，默认路径是 `sg100_teleop/config/avp_right_calibration.yaml`。
- `index_flexion`（食指 MCP 弯曲角）就是 CLAW / PINCH 的闭合量来源，也是 OpenPI 真机客户端 `--closure-source index_flexion` 用的特征；G7 接管可以改用拇指尖–食指尖距离（`aperture`），其标定证据在 OpenPI 仓。
- G7 手套输入复用同一套特征提取与这份标定：G7 没有掌骨传感器，骨架与掌骨近似是构造的，AVP 的标定不保证在 G7 上有相同的中立与满量程效果。

### 7.2 每条数据的 C（中立锚点）

C 用**下一帧新的、有效的右手跟踪帧**把当前的重定向目标缓存为零输出锚点（`request_neutral_calibration`），是相对锚点，不是机械零位。两种流程都是每条数据先保持中立姿态按 C、等待完成（工作台显示“锚点请求已提交，等待完成”，控制端打印 `Neutral calibration requested; waiting for the next NEW + VALID right-hand frame.`），再按 A。录制中与待确认期间 C 被锁定；归位移动未完成时不能建立新锚点。

### 7.3 G7 手套

- **SDK 手型（个人手型文件）**：用厂商的 `start.sh` 完成，之后用 `--glove-profile <文件>` 指定；它与人手特征标定文件用途不同。使用本仓的手部入口前先退出厂商程序，保证串口只被一个进程占用。`--glove-cache-dir` 可指定 SDK 参数缓存目录。
- **闭合量标定证据**（接管用）：在 OpenPI 仓，`scripts/biyi_real/g7_mode5_replay_check.py` 与 `make_closure_evidence.py`，见该仓 README 的 G7 一节。
- 本仓的 G7 接管排练工具（`run_g7_takeover_check`，第 8.3 节）会打印当时的闭合量与两端锚点，可以在实物上确认标定效果。

### 7.4 AVP 腕到 TCP 的坐标配置

`--avp-to-tcp-config <YAML>`：`translation_scale`（腕到 TCP 的平移增益）与固定的世界轴旋转矩阵 `avp_to_tcp_local_rotation`。仓库自带的 `sg100_teleop/config/avp_to_tcp_identity.yaml` 在文件头写明是**未标定的开发默认值**，不是实测的 Apple Vision Pro 轴向标定。

#### RM65 的 J6 前臂扭转控制

工作台和命令行的 `--wrist-roll-ik` 使用相同的控制逻辑。手腕平移控制 TCP 位置。J6 根据 `forearmWrist` 的相邻帧姿态变化跟随前臂拧动。每帧用关节点 26 到 25 的方向更新前臂轴，先扣除前臂改变指向产生的摆动，再判断剩余的轴向旋转。C 标定时的 J6 角度为中心，范围为 ±90°，同时受关节限位约束。

- `HOLD` 保持角度。经三帧中值滤波后，连续同向转动至少 3 个增量、累计至少 2°，平均速度达到 10°/s 并持续至少 50 ms 时进入 `ROTATING`。较慢的连续转动需要至少 250 ms 确认。停止判断使用最近约 100 ms 的净转角和方向一致性。阈值在 `sg100_teleop/control/forearm_twist_controller.py`。
- 缺少前臂关节（包括旧版 25 点输入）、轴退化或旋转异常时，J6 停止累计。跟踪中断超过 100 ms 或重新使能后，首个有效样本只重建参考，不补转。真机目标沿用原始有效帧的接收时间，默认超过 150 ms 未更新会触发机械臂目标超时保护。连续 3 次关节目标跳变超过 0.2 rad 时停止遥操作，需要重新标定。
- **先用第 8.4 节的仿真入口核对跟踪数据。** 在 `--verbose` 输出中查看 `[J6]` 的状态、目标角和三处累计扭转角（依次为手腕、前臂近腕端、前臂近肘端，单位为度，跟踪中断后重新累计）。分别平移、弯腕、握拳和主动拧动前臂。前三种动作应保持 J6 目标，最后一种应能双向跟随。若近腕端的扭转角跟着弯腕变化，或主动拧动时始终为零，先检查 AVP 骨架数据。合成帧测试无法确认具体设备能否独立测出前臂旋转。

### 7.5 头部相机初始参考图

把机器人摆到要作为参考的初始姿态，先拍一张 D455 照片，再在实时预览里叠加反色背景：实时画面与初始照片一致时叠加结果接近均匀灰色，场景偏移会留下轮廓。

```bash
python -m sg100_teleop.camera.view_head_camera_reference            # 拍照并打开预览窗口
python -m sg100_teleop.camera.view_head_camera_reference --serial <D455_SERIAL> --alpha 0.5 --output-dir recording/head_camera_reference
python -m sg100_teleop.camera.view_head_camera_reference --reference-image recording/head_camera_reference/<已反色的参考图>.png --alpha 0.5
python -m sg100_teleop.camera.view_head_camera_reference --capture-only      # 只拍照，适合没有桌面窗口的环境
```

默认自动选择唯一的 D455，多台时用 `--serial` 指定；RGB 640×480 @ 30 fps，使用项目现有的 D455 曝光与增益，预热 2 秒后拍照；原图、反色图 PNG 与相机信息 JSON 保存到 `recording/head_camera_reference/`，文件名含时间。窗口默认 50% 实时 + 50% 反色背景，滑块 `Live weight %` 调整；`O` 叠加、`L` 实时、`B` 背景、`Q` / `Esc` 退出。`--reference-image` 只读取该图，不重新拍照；反色图必须与 `--width` / `--height` 完全一致（脚本不缩放）。工作台里“设为初始参考”保存的是配置文件旁的 `<配置文件名>-head-reference.jpg`，经 `/api/reference.jpg` 显示。这个脚本独占 D455 的 RGB 流，用 Recorder 或 RealSense Viewer 采集同一台相机前先关闭它。

### 7.6 深度诊断与上游相机内参工具

```bash
python -m sg100_teleop.camera.diagnose_realsense_depth --serial <序列号> [--width 640 --height 480 --fps 30 --seconds 10.0 --preview-dir <目录> --quiet-per-frame]
```

上游 VisionProTeleop 还带着给 AVP 外接 USB 相机做内参标定的脚本（`scripts/calibrate_intrinsics.py`、`stereo_calibration.py`、`verify_intrinsic_calibration.py`、`generate_calibration_boards.py`、`generate_aruco_verification_board.py`、`debug_extrinsic_samples.py`，用 `--help` 查看参数）。它们属于上游的视频流功能，本仓的数采流程不使用。

## 8. 其他入口

### 8.1 独立 Recorder

```bash
python -m sg100_teleop.data_collection.run_vla_raw_recorder \
  --telemetry 127.0.0.1:5560 --required-cameras head,right_wrist --camera-modalities rgb \
  --head-serial <D455_SERIAL> --wrist-serial <D405_SERIAL> \
  --instruction "<任务指令>" --output-dir recording/vla_raw --hz 30
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--telemetry` | `127.0.0.1:5560` | 遥测的 HOST:PORT；camera-only 采图用字面值 `optional` |
| `--required-cameras` | `head,right_wrist` | 正式支持 `head` 或 `head,right_wrist`（D405 未到位时显式用 head-only） |
| `--camera-modalities` | `rgb` | `rgb` 或 `rgb,depth` |
| `--head-serial` | 必填 | D455 序列号（机型会被核对） |
| `--wrist-serial` | 无 | D405 序列号；双相机模式必需 |
| `--instruction` | 无 | 任务指令；`On` 时冻结 |
| `--output-dir`、`--hz` | `recording/vla_raw`、`30` | RAW 根目录与主时间线频率 |
| `--width`、`--height`、`--camera-fps` | `640`、`480`、`30` | 相机采集格式 |
| `--max-*-age-ms` | `100` | 臂命令 / 反馈、手命令 / 反馈、相机、遥测各自的最大数据龄 |
| `--writer-queue-size` | `180` | 写入队列长度 |

`On` 被拒绝时检查：两台相机是否 READY、`--required-cameras` 与实际设备是否一致、控制端是否带 `--telemetry-publish` 且地址端口完全一致、控制程序是否仍在运行。

两种不接真机的 bring-up（都不动机器人）：

- **H1，只有 D455**（验证相机采集与时间对齐）：`--telemetry optional --required-cameras head --camera-modalities rgb`，只需要 `--head-serial`。输出 head RGB 的 raw episode；机器人数组全是 NaN、valid 全为 False 是正确行为。
- **H2，D455 + 仿真遥测**（验证 AVP 的 desired 命令链、遥测与相机同步）：终端 1 用第 8.4 节的仿真命令并加 `--telemetry-publish 127.0.0.1:5560 --telemetry-publish-hz 100`；终端 2 的 Recorder 用 `--telemetry 127.0.0.1:5560 --required-cameras head`。先启动终端 2 让相机与 UDP 接收端 READY（UDP 是 best-effort），终端 1 跟踪稳定后按 C、等 1～2 秒，再在终端 2 输入 `On`。预期 `robot_desired_qcmd_17d_valid` 接近 1；仿真路径没有真机后端的生效命令缓存时 `robot_qcmd_17d_valid` 可以为 0、effective17 保持 NaN，这是预期行为。H2 不验证真实的硬件执行命令。

### 8.2 手部遥操（只控制 SG100）

```bash
python -m sg100_teleop.run_hand_teleop \
  --hand-source g7 --glove-sdk-dir <G7_SDK 目录> --glove-port <G7 串口> \
  --no-mujoco --hand-backend real \
  --hand-sdk-dir <SG100_SDK_Publish> --hand-port /dev/ttyUSB0 --verbose
```

不连接 RM65、不建 MuJoCo 模型与 viewer、不加载 IK、不向 AVP 上传场景。G7 输入不需要 Vision Pro 与 `--ip`；切回 AVP 输入改为 `--hand-source avp --ip <AVP_IP>` 并去掉 `--glove-*`。连接后保持零输出，等有效手部数据后在同一个终端依次输入 `C`、`A`（**每条命令后按回车**）：C 缓存当前重定向目标作为零输出锚点，A 启用控制；`D` 撤销控制并恢复被动输出，再次控制需重新 C、A；`E` 锁存停止直到重启；`Q`、Ctrl-C 或关闭终端会停止并退出。启动不执行回初始手势或回零。只控制部分关节时加 `--sg100-real-joints index_j3` 之类的列表，其余关节保持零输出。

| 参数 | 默认 | 说明 |
|---|---|---|
| `--hand-source` | `avp` | `avp` 或 `g7` |
| `--glove-sdk-dir` | `$G7_SDK_DIR` 或 `~/G7_sdk_1.2.8.7_linux_x86_64` | G7 SDK 目录 |
| `--glove-port`、`--glove-baudrate`、`--glove-profile`、`--glove-cache-dir` | —、`921600`、—、— | G7 串口、波特率、个人手型文件、参数缓存 |
| `--no-mujoco` | 关 | 不创建 MuJoCo 模型与 viewer |
| `--hand-backend` | `dry-run` | `dry-run` 只检查手套与重定向输出，不打开 SG100；`real` 需要串口 |
| `--hand-port`、`--hand-baudrate`、`--hand-sdk-dir` | —、`1000000`、AVP-SG100 的默认查找 | SG100 |
| `--control-hz` | `100` | 下发频率 |
| `--ip`、`--connection-timeout` | —、`30` | AVP 输入时的地址与各等待阶段超时 |
| `--calibration` | `sg100_teleop/config/avp_right_calibration.yaml` | 人手特征标定文件 |
| `--duration`、`--log-dir`、`--verbose` | —、`recording/hand_<时间>`、关 | 运行时长、错误日志目录、详细日志 |
| `--filter-tau`、`--max-velocity`、`--tracking-timeout`、`--semantics` | `0.06`、`4.0`、`0.1`、— | 滤波、限速、跟踪超时、关节语义配置 |

丢帧超时、无效解、输入断点、连接 epoch 变化或反馈异常都会撤销控制，恢复后需要重新 C / A。真机错误日志写入 `recording/hand_<时间>/real_hardware_errors.jsonl`。`python -m sg100_teleop.sim.run_avp_sg100_sim` 是保留的原手部仿真入口，接受相同的输入与真机参数；省略 `--no-mujoco` 时继续运行本地 MuJoCo 手部仿真。

### 8.3 G7 接管排练工具

`run_g7_takeover_check` 只接 G7 手套与 SG100，不接臂、相机和策略（臂固定在零位），用途是在实物上走一遍 G7 → 特征 → 标定 → 闭合量 → 抓握模式控制 → `JointCommandFilter` → SG100 这条链，并走一次真实的接管。默认 `--hand-backend dry-run`，不打开 SG100。

```bash
python -m sg100_teleop.run_g7_takeover_check --replay <录制目录>          # 回放一次 G7 录制，不需要硬件
python -m sg100_teleop.run_g7_takeover_check --hand-backend real --hand-port /dev/ttyUSB0 --hand-sdk-dir <SG100_SDK 目录> --glove-port <G7 串口> --glove-sdk-dir <G7 SDK 目录>
```

操作顺序：`C` 锚定（零输出）、`A` 使能、`P` 收敛到模式姿态、`T` 接管（此刻不动），之后 `1/2/3/5/6` 切模式、`done`、`stop`，`D` 释放、`E` 急停、`Q` 退出。切到 **1 / 2** 时，上一模式里不跟手的关节（保持的、由闭合量驱动的）会经限速斜坡走到提出切换那一拍手套的位姿；跟手的关节保持连续；切到 **3 / 5 / 6** 的预设位姿行为不变；接管那一拍手不动。每次运行用一个尚不存在的日志目录（默认 `recording/g7_takeover_check_<时间>`）。`P` 与 `T` 会打印当时的手套闭合量与两端锚点。主要参数：`--mode {1,2,3,5,6}`（默认 5）、`--closure avp|aperture`（闭合量来源）、`--aperture-neutral-mm` / `--aperture-active-mm`、`--replay` / `--replay-speed`、`--calibration`、`--duration`、`--log-dir`；真机模式默认**不取**工位运动锁，`--station-lock` 是工位负责人的显式选择，`--no-station-lock` 被接受、是空操作。这个工具不在数据管线内，不产生训练数据。

### 8.4 仿真入口

不动真机地验证 AVP、IK 与手部重定向（需要 Vision Pro；输出 MuJoCo / AVP 仿真，并在 `recording/` 下产生运行器自身的轻量仿真状态记录）：

```bash
python -m sg100_teleop.sim.run_avp_arm_hand_sim \
  --ip <AVP_IP> \
  --calibration sg100_teleop/config/avp_right_calibration.yaml \
  --usdz sg100_teleop/assets/rm65_sg100/usdz/rm65_sg100_avp_grasp_v8_compat.usdz \
  --wrist-roll-ik --arm-backend sim --hand-backend sim --verbose
```

等有效跟踪后在 MuJoCo viewer 按 C 建立相对锚点，再用数字键切换抓握模式（`6` 为 Biyi 的两指联动）。其余仿真与资产脚本（场景查看、demo 场景、单关节扫描、USDZ 导出等）都在 `sg100_teleop/sim/`、`recording/`、`tools/` 下，用 `--help` 查看参数；离线渲染脚本默认 `MUJOCO_GL=egl`。

### 8.5 数据工具

```bash
# 保存后检查一条 RAW episode（时长、30 Hz tick、RGB 文件数与帧索引、各路 age / valid、writer 错误、指令）
python -m sg100_teleop.data_collection.inspect_vla_episode recording/vla_raw/episode_000000.npz
# RAW → curated episode（清洗；DAgger 批次由数据工程仓调用同一个命令）
python -m sg100_teleop.data_collection.build_curated_episode recording/vla_raw/episode_000000 [--output-dir <目录>] [--include-desired] [--allow-empty]
# curated 的 JSON Lines 清单：每条 episode 的可训练窗口起点，窗口长度为 --horizon
python -m sg100_teleop.data_collection.training_manifest --horizon 8 recording/vla_curated/episode_000000
# 从 curated 轨迹切出回放命令（只导出文件，不驱动硬件）
python -m sg100_teleop.data_collection.export_replay_commands recording/vla_curated/episode_000001/trajectory.npz --target hand --output hand_qcmd_canonical_rad.npy
# 从外部 exporter 的 export_provenance.jsonl 与原 curated metadata 生成来源清单
python -m sg100_teleop.tools.lerobot_episode_sources <EXPORT_DIR>
```

- `inspect_vla_episode` 也接受 curated 目录或 `trajectory.npz`（自动识别，输出 transition 级的派生时间指标）；`inspect_episode.py` 是更详细的检查器（`--dump-transition`、`--dump-failures`、`--json`、`--all`）。
- `export_replay_commands`：`--target arm|hand|arm_hand` 切 `(N,6)` / `(N,11)` / `(N,17)`；默认 `--source effective`（硬件实际执行的语义），`--source desired` 导出 AVP 意图并在文件名与 sidecar 里强制标记；输出 `.npy` 附 `.json` sidecar，`command_semantics` 为 `FINAL_EFFECTIVE_BACKEND_COMMAND` 或 `DESIRED_INTENT_NOT_HARDWARE_EXECUTED`；`--nan fail|drop`。它只导出文件；真实回放必须经过既有的 backend safety / limiter / allowlist / hardware interface（SG100：canonical rad → safety / allowlist → `F_cmd` → rad→deg → `SetHandControl`）。

### 8.6 USDZ 导出

给官方 Tracking Streamer 客户端导出 MuJoCo 场景：官方转换器输出的是嵌套的关节化 USD 场景，而 `CombinedStreamingView` 会递归驱动 body 下的每个视觉叶节点，所以本工具把转换结果改写成每个 MuJoCo body 都是 `Geometry` 的直接子节点、只带自己的默认视觉。在 USDZ 环境里运行：

```bash
.venv_usdz/bin/python -m sg100_teleop.tools.export_avp_mujoco_usdz --xml <scene.xml> --output <scene_compat.usdz> [--keep-intermediate] [--initial-keyframe] [--verbose]
```

## 9. 系统工作原理

### 9.1 控制面与数据面

```text
AVP
 ├─ 腕部位姿 → 映射 / 滤波 / IK → 臂目标（arm_q_goal_rad）────────┐
 └─ 手部跟踪 → 重定向 / 滤波 → 手部目标（hand desired qcmd）──────┤
                                                                  ▼
                                                              遥测（UDP）
                                                                  ▼
D455 头部 ─┐                                           因果 30 Hz Recorder
D405 腕部 ─┴──────────────────────────────────────────────────────┤
                                                                  ▼
                                                            NPZ + 媒体

DESIRED / INTENT（想要的）
       ↓
backend safety / limiter / allowlist
       ↓
EFFECTIVE / FINAL COMMAND（真正下发的）
       ↓
hardware
       ↓
MEASURED / FEEDBACK（测到的）
```

控制面与数据面相互独立。Recorder 只接收 UDP 缓存和相机数据；它不创建 robot backend、不发送 command，也不把 `On` 当成 robot enable。臂链路：AVP 腕部位姿 → 映射 / 滤波 / IK → `arm_q_goal_rad` → 连续性与安全限幅 → 发送时序 → `arm_qcmd_sent_rad`。手部链路：

```text
AVP 手部骨架 / G7 SDK 的 21 个点
  → AVPHandAdapter + HandCalibration（第 7.1 节的标定文件）
  → SG100Retargeter（sg100_teleop/retargeting/sg100_retargeter.py）
  → sg100_joint_semantics.yaml 的关节语义与限位
  → JointCommandFilter
  → SG100RestrictedAVPBackend / SG100SDKDriver → SG100
```

### 9.2 滤波与限速

- 手部命令经 `JointCommandFilter`（默认 `tau = 0.06` s、`max_velocity = 4 rad/s`）做斜坡；抓握模式切换与人工纠正都经过同一滤波，记录的是生效命令。
- 臂：`--arm-follow low|filter|high` 选择 RM65 `rm_movej_canfd` 的 follow 模式（low：follow=False；filter：follow=True + trajectory_mode=2；high：follow=True 原始；默认 low）；`--arm-safety-profile 10|25|50` 按 10 → 0.5 rad/s 与 2.0 rad/s²、25 → 1.25 与 5.0、50 → 2.5 与 10.0 缩放真机限幅（默认 10）。
- 生效命令与期望命令不同是正常现象（限幅、滤波、限速都在起作用）；数据里两层分开保存（第 10.3 节）。

### 9.3 抓握模式的目标

模式是并列入口，可从任意模式直接切换到另一个；切换保留已有的 `C` 标定与 `A` 授权状态，沿用同一目标、滤波和 backend 下发链路。

| 模式 | 说明 |
|---|---|
| 1 FREE | 手部目标直接跟随 AVP 手部输入 |
| 2 HAND | 手形模式：`index_j1`、`little_j1` 锁定为 0 |
| 3 CLAW | 夹爪模式，见下表 |
| 4 SCRIPT | 脚本控制：切入时先到脚本自己的张开爪形，之后不跟随 AVP 的手指输入；`J` 闭合、`K` 保持、`L` 张开。它的姿态与开合逻辑和模式 3 的联动相互独立 |
| 5 PINCH | 捏取模式，见下表；按 `5` 会退出 SCRIPT 并恢复 AVP 手部输入 |
| 6 TWO_FINGER | Biyi 两指联动：切入时先平滑到张开姿态（`thumb_j2 = −149°`，其余联动关节为 0°），之后只用食指的两个输入：`thumb_j2 = index_j2 − 149°`、`little_j2 = index_j2`、`middle_j1 = −index_j2`、`thumb_j3 = index_j3 = middle_j2 = little_j3 = min(食指 J3 输入, 60°)`；`thumb_j1` / `index_j1` 持续锁定 +90°，`little_j1 = −90°`。SG100 的中指只有 `middle_j1` / `middle_j2`，分别对应近端屈伸和末节，近端使用负方向；其他手指的独立输入无效 |

CLAW（3）与 PINCH（5）都只用标定后的食指近端屈曲 `canonical.index_flexion`（截取到 `[0, 1]`）作为开合进度 `c`，不分别跟随不同的人手手指；`c = 0` 张开、`c = 1` 夹合，联动的关节同启同停、等角度联动。

| SG100 关节 | CLAW 目标（canonical） | PINCH 目标（canonical） |
|---|---|---|
| J1 `thumb_j1` | 固定 +90°，不跟随侧摆 | 固定 +90° |
| J2 `thumb_j2` | −149° + 90° × c | −114.59° + c × 84.59° |
| J3 `thumb_j3` | 固定 +50° | 固定 +50° |
| J4 `index_j1` | 固定 0°，不跟随侧摆 | 固定 0° |
| J5 `index_j2` | +90° × c | c × 84.59° |
| J6 `index_j3` | 固定 +50° | 固定 +50° |
| J7 `middle_j1` | −90° × c（canonical 屈曲为负） | 固定 0° |
| J8 `middle_j2` | 固定 +50° | 固定 0° |
| J9 `little_j1` | 保持夹爪外翻姿态，按当前下限限位至 −3.14 rad | 固定 0° |
| J10 `little_j2` | +90° × c | 固定 0° |
| J11 `little_j3` | 固定 +50° | 固定 0° |

切换时固定关节先平滑到位，到位后持续保持；四个近端目标同启同停、等角度联动。实现使用弧度与未舍入的角度；固定角度与行程都在当前 canonical 限位内。这是同步的夹合结构，不保证全行程夹持面严格平行，真实接触效果仍需真机验证；真实运动仍经过下游滤波、限速与安全门控。

RAW recorder 从后端已接受的最终有效命令构建 action，保持 RAW v4 的 `robot_qcmd_hand_domain=sdk_user_rad`；canonical → SDK 的手部符号转换（`[3,6,8]` 三个关节）只执行一次。数据工程仓对该域直接导出，只对历史的 `canonical_rad` action 做兼容转换，不应额外翻转符号或改写历史数据；关节顺序、17 维合同、有效性、时间戳与实测反馈的证据要求都不变。

## 10. 数据：RAW、Curated 与 17 维合同

### 10.1 两层数据与目录布局

```text
recording/vla_raw/                 # RAW：完整原始采集证据（不可变，只增不改）
  episode_000000.npz
  episode_000000_media/
    metadata.json                 # 仅带标签的 episode 有
    head/rgb/000000.jpg
    right_wrist/rgb/000000.jpg    # 仅启用腕部相机时；rgb,depth 模式另有 depth/*.png

recording/vla_curated/             # CURATED：清洗后的 30 Hz 训练轨迹
  episode_000000/
    metadata.json
    trajectory.npz
    cleaning_report.json
    media/head/rgb/000000.jpg
```

- **RAW** 是 replay / audit 的唯一追溯源：recorder 落盘的全部 native 字段与媒体，包括遥测、序号、数据龄、writer 诊断与可选的深度。
- **CURATED** 由 `build_curated_episode.py` 从 RAW 独立生成：经校验、清洗、因果 transition 构建的 30 Hz 训练轨迹，只含有效的 transition（第 10.6 节）。
- 只有 `Y` 之后 pending 目录才永久保存（第 10.2 节）。现场检查用 `inspect_vla_episode`：对 RAW 输出 schema、帧数、时长 / 频率、相机、遥测速率 / 数据龄、desired / effective / qpos 的 17 维有效比例、native 频率、臂手偏差、desired 与 effective 的差异、训练状态与校验结果。

### 10.2 RAW episode 的规则

- **命名与编号**：`episode_XXXXXX.npz`，下一条编号 = 现有最大编号 + 1；**只有 `Y` 保存成功后编号才增加**，丢弃、Reset、I 重录都不改变它。写入是原子的（临时 npz → 改名，媒体目录从 `.pending_<id>` 改名），不覆盖已有 episode。
- **时间线**：30 Hz 主时间线，但相机、机械臂、手和遥测各自保留时间戳、序号、数据龄与有效性——不能仅凭数组非空判断数据有效。`On` 前允许相机 / 遥测预热与 C 标定，但不产生数据行；`Off` 被接受后立即固定停止时刻，之后不再有新的 tick、数据行或媒体入队。
- **标签**（`metadata.json`）：`episode_tags` 里的 `failure_recovery` 只由录制中 I 重录触发，`dagger` 只由保存时回答 `d/D`（或从 DAgger 初始姿态开始）触发，两者独立、可同时存在，不改变 RAW 数组；`episode_source` 为 `clean_demo` 或 `reconstructed_recovery`。
- **17 维合同** `rm65_sg100_joint17_v1`：`state[0:6]` 为 RM65 六个关节的实测位置，`state[6:17]` 为 SG100 十一个关节的反馈；`action[0:6]` 为 RM65 实际下发的命令，`action[6:17]` 为 SG100 实际生效的绝对命令；单位 rad，手部为 SDK-user 弧度。关节顺序见第 10.4 节。相机角色 `head`（D455）与 `right_wrist`（D405）。
- **状态**：由于 SG100 的精确 canonical 反馈映射 `F_fb` 尚未独立验证，Recorder 如实写 `training_ready=False`、`dataset_status=RAW_CAPTURE_QUARANTINED`——数据是待校准的 RAW 证据，不是可直接宣称可训练的状态—动作数据，也不表示相机或 Recorder 损坏。在这些条件满足前，不要强行生成或发布为正式训练数据。
- **下游**：数据工程仓（`heymandex-vla-data-engineering`）读取 `raw/` 目录，经 D2 清洗（本仓的 `build_curated_episode.py`）、D3 质检、LeRobot v2.1 导出、本地验证与按需发布到 HF；G7 手部接管的 RAW（`hand_only_v1`）由 OpenPI 的真机客户端写出，同样交给数据工程仓处理。

完整字段与校验规则见 `sg100_teleop/data_collection/VLA_RAW_DATA_COLLECTION.md` 与 `ARM_HAND_DATA_CONTRACT_V1.md`。

### 10.3 NPZ 字段语义：DESIRED、EFFECTIVE、MEASURED

- **DESIRED / INTENT**：AVP / 策略 / 重定向器想执行什么，尚未经过 backend 安全处理。
- **EFFECTIVE / FINAL COMMAND**：经过 limiter / allowlist / safety 之后真正提交到 backend 或硬件边界的命令。
- **MEASURED / FEEDBACK**：backend 的真实反馈；不得由 desired、qcmd 或 MuJoCo qpos 冒充。

| 字段 | 形状 | 单位 | 层 | 含义 | 用途 | 有效条件 |
|---|---|---:|---|---|---|---|
| `arm_q_goal_rad` | `(N,6)` | rad | DESIRED | AVP 腕部映射 + IK 得到的 RM65 绝对目标 | 溯源 / 调试 | 遥测新鲜、跟踪有效且已锚定、有限值 |
| `arm_qcmd_sent_rad` | `(N,6)` | rad | EFFECTIVE | 连续性 / 安全限幅与发送时序之后成功提交给 backend / CANFD 的最终命令 | 真机 action 分量 | `arm_command_valid` |
| `arm_qpos_rad` | `(N,6)` | rad | MEASURED | RM65 backend 反馈；不是目标也不是上一帧命令 | 真机 state 分量 | `arm_feedback_valid` |
| `hand_qcmd_retargeted_canonical_rad` | `(N,11)` | rad | DESIRED | AVP 手 → canonical 重定向 → `JointCommandFilter` 之后的目标 | 溯源 / 调试 | 遥测新鲜、跟踪有效且已锚定、有限值 |
| `hand_qcmd_effective_canonical_rad` | `(N,11)` | rad | EFFECTIVE | 安全 / allowlist / 斜坡之后的最终 canonical 命令 | 真机 action 分量 | `hand_command_valid` |
| `hand_qcmd_sdk_deg` | `(N,11)` | deg | WIRE / SDK | `F_cmd` + 弧度→角度之后送到 SG100 SDK 边界的数据 | 线上调试 | `hand_command_valid` |
| `hand_feedback_sdk_rad` | `(N,11)` | rad | RAW FEEDBACK | MODE7 反馈的角度→弧度；**不是 canonical** | SG100 原始调试 | `hand_feedback_valid` |
| `hand_qpos_canonical_rad` | `(N,11)` | rad | MEASURED CANONICAL | 只有 `F_fb` 验证之后才成立 | 真机 state | `hand_feedback_canonical_valid` |
| `robot_desired_qcmd_17d_rad` | `(N,17)` | rad | DESIRED | 臂目标 + 手部重定向目标 | 意图 / 调试 / H2 | `robot_desired_qcmd_17d_valid` |
| `robot_qcmd_17d_rad` | `(N,17)` | rad | EFFECTIVE | 臂已发送命令 + 手部生效命令；**绝不是 desired 的别名** | 验证后的真机 action | `robot_qcmd_17d_valid` |
| `robot_qpos_17d_rad` | `(N,17)` | rad | MEASURED | RM65 反馈 + canonical 的 SG100 反馈 | 验证后的真机 state | `robot_qpos_17d_valid` |

desired17 只有在臂与手的 desired 都来自新鲜、有效、已锚定的遥测且全部有限时才有效，否则整行 NaN（不补零、不用上一帧填充）。effective17 只拼接生效分量，缺失时绝不回退到 desired。Episode 级的来源说明字段：`robot_desired_qcmd_semantics`、`robot_effective_qcmd_semantics`、`robot_qpos_semantics`。

**用哪个字段**：调试 AVP 意图用 `robot_desired_qcmd_17d_rad`；验证过的真机示教 action 用 `robot_qcmd_17d_rad`；训练用的机器人状态用 `robot_qpos_17d_rad`；SG100 原始 SDK 调试用 `hand_feedback_sdk_rad`。`F_fb` 验证前，**绝不能**把原始 MODE7 反馈当作 canonical 状态。若未来决定用 desired 作 action，必须形成显式的数据集策略，不能静默切换。

### 10.4 17 维顺序与臂 / 手切片

`robot_joint_names` 是顺序的权威：

```text
 0 rm65_joint1
 1 rm65_joint2
 2 rm65_joint3
 3 rm65_joint4
 4 rm65_joint5
 5 rm65_joint6
 6 thumb_j1
 7 thumb_j2
 8 thumb_j3
 9 index_j1
10 index_j2
11 index_j3
12 middle_j1
13 middle_j2
14 little_j1
15 little_j2
16 little_j3
```

臂 6 维与手 11 维在运行时按切片拆分（代码常量 `ARM_SLICE`、`HAND_SLICE` 由关节名数量得出，即 `(0, 6)` 与 `(6, 17)`），不在 Curated 或训练数据里重复保存拆开的数组：

```text
Observation state: (17,)
Arm slice:  [0:6]      # robot_qpos_17d_rad[..., 0:6]
Hand slice: [6:17]     # robot_qpos_17d_rad[..., 6:17]

Action: (17,)
AHFE arm target: action[..., 0:6]
AHFE hand target: action[..., 6:17]

Action horizon: 50（以最终 OpenPI π0.5 config 为准）
Adapter 输出: (50, 17)
AHFE 运行时切片: arm (50, 6) / hand (50, 11)
```

### 10.5 相机模态、时钟与遥测速率

**相机模态**：正式采集默认 `--camera-modalities rgb`——头部 D455 RGB + 腕部 D405 RGB。深度不直接进入图像编码器，能力保留；研发与几何调试用 `--camera-modalities rgb,depth`，保存对齐到彩色图的原始 Z16 `uint16` PNG。`--required-cameras head` 是 D455 单相机的 bring-up；RGB-only 不创建深度目录，NPZ 的深度字段写禁用哨兵值。

**CONFIGURED RATE（配置速率）、OBSERVED RATE（实测速率）、DATASET RATE（数据集速率）三者不能混写。** configured 是配置请求的值；observed 必须来自 RAW 证据（由序号 / 时间戳推导）；dataset 是 30 Hz 的主时间线。

| 来源 | CONFIGURED RATE | OBSERVED RATE 的依据 | DATASET RATE |
|---|---|---|---|
| AVP 跟踪 | 约 60 Hz（`--tracking-hz`） | 随调用方 / 网络变化，查 RAW | 30 Hz 因果采样 |
| 臂 IK / 目标更新 | 约等于跟踪速率 | 随 AVP 跟踪 | — |
| RM65 sender（CANFD） | `--arm-send-hz`，默认 100 Hz（与 follow 模式无关） | 由 RAW 的 `arm_qcmd_sequence` 与源时间戳推导 | 30 Hz 因果采样 |
| RM65 反馈（TCP 轮询） | 默认 50 Hz | 必须逐条 episode 用 RAW 实测 | 30 Hz 因果采样 |
| SG100 期望手部更新 | 约 AVP / 重定向速率 | 随 AVP 跟踪 | 30 Hz 因果采样 |
| SG100 厂商调度器 | 约 100 Hz 的缓存重发 | **调度器 100 Hz 不等于 100 Hz 的独立动作** | 30 Hz 因果采样 |
| SG100 反馈 | 历史上约 100 Hz | 必须用 RAW 的实测数据 | 30 Hz 因果采样 |
| D455 / D405 | 30 Hz | RAW 的帧号 / 主机时间戳 | 30 Hz 因果采样 |
| 外部遥测 | 请求值，例如 100 Hz | 受调用方循环限制（H2 实测约 50.8 Hz） | 30 Hz 因果采样 |
| 数据集 | — | — | 固定 30 Hz |

30 Hz 采样器在每个 tick 选择 `source_timestamp <= dataset_tick` 且 `>= episode_start`（`On` 边界）的最新因果样本，并记录时间戳、数据龄、序号与有效性；各来源的时间戳不会完全相同。`On` 之前产生的来源只能以无效的身份出现在 tick 0，不进入正式样本。

`--telemetry-publish-hz 100` 是**请求的上限 / 节流目标**。Publisher 没有独立定时线程，由运行器主循环在到达周期时调用，所以实际速率受调用方循环限制。看质量用 `telemetry_effective_hz`、`telemetry_age_mean_ms / p95 / p99 / max` 与遥测序号的间隙。有效速率由 UDP 发布序号与 `publish_monotonic_ns` 推导；即使 30 Hz 采样器跳过了中间的包，也用序号差估计发布调用的速率。Episode 保存 `telemetry_publish_hz_requested` 与 `telemetry_publish_hz_effective`。H2 v2 实测：请求 100 Hz，实际约 50.82 Hz；不需要为追求 100 去改造控制线程。

**Native rate 与 30 Hz 数据集的关系**：RAW 是 native 速率的证据，Curated 是按物理时间对齐的训练轨迹。30 Hz 因果采样会跳过中间的 native event，所以从 Curated **无法**完整恢复 100 Hz 的 RM65 命令、50 Hz 的 RM65 反馈、约 100 Hz 的 SG100 反馈等 native event 速率。Inspector 对 RAW 输出由序号差估计的 native 实测频率（证据不足时明确写 `NOT EXACTLY OBSERVABLE`），对 Curated 明确打印：

```text
NATIVE EVENT RATE: NOT EXACTLY RECOVERABLE FROM CURATED DATA
```

禁止用 30 Hz 的数据集 tick 冒充 native 频率，也禁止为了从 Curated 恢复 native 速率而重新加入序号字段。native event 的完整证据只存在于 RAW（每个来源的时间戳 / 序号 / 载荷）；Curated 只保留 30 Hz transition 级的 4 个 native 源时间戳。若将来需要独立的 native event stream 文件，必须与 30 Hz Curated 分开设计。

### 10.6 Curated v1：布局、因果性与分段

```text
recording/vla_curated/episode_XXXXXX/
  metadata.json         # 训练契约元数据（一次性，不逐 tick 重复）
  trajectory.npz        # 只含被接受的 transition 的核心数组
  media/
    head/rgb/000000.jpg         # 密集编号 0..M-1，与 trajectory 的行对齐
    right_wrist/rgb/000000.jpg  # 仅双相机来源
  cleaning_report.json  # 拒绝统计 / 分段 / 就绪阻塞项
```

`metadata.json`：`episode_id`、`language_instruction`、`dataset_hz`、`joint_names[17]`、`arm_slice`、`hand_slice`、`camera_roles`、`schema_name` / `schema_version`（curated）、`source_schema_name` / `source_schema_version`、`source_episode_path`、`hardware_execution`、`training_ready`、`dataset_status`、`action_representation`、`action_unit`、`state_representation`、`state_unit`、`segment_offsets`。

`trajectory.npz`（每行一个因果 transition `s_k, a_k, s_{k+1}`，v1 已定稿）：

| 字段 | 含义 |
|---|---|
| `source_tick_index` / `next_state_tick_index` | RAW tick 溯源（next = source + 1） |
| `state_timestamp_ns` | `max(arm_qpos_source, hand_qpos_source)`：统一的 state 时刻 |
| `action_timestamp_ns` | `max(arm_qcmd_source, hand_qcmd_source)`：统一的 action 时刻 |
| `next_state_timestamp_ns` | 下一拍两侧反馈时刻的最大值（从 RAW 第 k+1 行取，不落盘 next 的分量数组） |
| `arm_qpos_source_timestamp_ns` / `hand_qpos_source_timestamp_ns` | state 两侧的 native 反馈时刻（臂手偏差的唯一依据） |
| `arm_qcmd_source_timestamp_ns` / `hand_qcmd_source_timestamp_ns` | action 两侧的 native 命令时刻 |
| `robot_qpos_17d_rad` / `robot_qcmd_17d_rad` | 唯一的 state / action 存储（rad） |
| `head_rgb_frame_index` / `right_wrist_rgb_frame_index` | curated 媒体索引；允许重复引用同一张媒体（RGB 去重），未启用腕部相机时恒为 -1 |
| `robot_desired_qcmd_17d_rad` | 可选的来源记录（`--include-desired`） |
| `expert_action_mask` / `hand_mode_generation` | 可选：只有 G7 手部接管来源（`hand_only_v1`）的 RAW 才带，随被接受的 transition 一起写入 |

**逐分量因果性**（v1 定稿的核心）：接受一个 transition 不能只看统一的 `state <= action < next_state`，清洗器对两侧分别验证：

```text
ARM:  arm_qpos_ts[k]  <= arm_qcmd_ts[k]  < arm_qpos_ts[next_state_tick]
HAND: hand_qpos_ts[k] <= hand_qcmd_ts[k] < hand_qpos_ts[next_state_tick]
```

ARM 因果通过**且** HAND 因果通过才接受该 transition。统一时间戳（三者的最大值）只是 trajectory 的展示 / 对齐层，不替代逐分量因果性。有效 action 不存在时 transition 无效，**绝不**回退到 desired。

**分段与动作窗口**：`metadata.segment_offsets`（如 `[0, 101, 300]`）——segment 0 是行 `[0,101)`，segment 1 是行 `[101,300)`；首项必须是 0、末项必须是 N、严格递增。同一 segment 内相邻行必须满足 `source_tick_index[k+1] == next_state_tick_index[k]`，否则切开 segment。取动作窗口 `actions[i:i+50]` 时**禁止跨 segment**，否则窗口会把跟踪丢失、遥测中断、无效反馈两侧不同的连续物理轨迹拼在一起。切分依据只用 RAW 里已可观察的信号：

- tick 不连续（被拒的 transition 造成）→ 切分；
- `estop_latched` → 结束当前 segment（急停是切分，不删除有效数据）；
- `tracking_valid` / `telemetry_valid` 丢失 → 切分；
- `A` / `D` **不是** segment 边界（`A` 之前与 `D` 之后的少量静止状态保留）。

已知限制：RAW 当前没有显式记录 AVP 重新锚定（`C`）的事件，Curated v1 不为此新增事件 schema；正式流程禁止在 episode 中按 `C`（标准流程 `C → 稳定 → On`），正常的训练 episode 本就不应包含重新锚定。

`cleaning_report.json`：`source_episode_path`、`raw_tick_count`、候选 / 接受 / 拒绝的 transition 数、`invalid_reason_counts`（按位的原因统计，含 `ARM/HAND/UNIFIED_CAUSALITY_INVALID`）、`rejected_tick_ranges`、`segment_count`、`segment_offsets`、`segment_event_split_count`、`time_range_*`、`training_blockers`、`quality_summary`。Curated 的主 trajectory **不**保存 `transition_valid` / `invalid_reason_mask`——存在于 Curated 即有效；被拒 transition 的明细回 RAW 查。

**哪些数据进入哪一层**：

| 字段 | RAW | Curated | 训练 | 用途 |
|---|---|---|---|---|
| `robot_qpos_17d_rad` | 是 | 是 | 是 | `observation.state`（实测） |
| `robot_qcmd_17d_rad` | 是 | 是 | 是 | `action`（生效的后端命令） |
| 头部 / 腕部 RGB | 是 | 是（只含被接受的） | 是 | `observation.image` |
| `language_instruction` | 是 | 是 | 是 | 语言条件 |
| 4 个 native 源时间戳 | 是 | 是 | 否 | 时序 / 因果审计 |
| `robot_desired_qcmd_17d_rad` | 是 | 可选 | 否 | 来源 / 安全审计 |
| 臂 / 手拆分数组（6 维 / 11 维） | 是（分量） | 否 | 运行时切片 | 臂手分解 |
| `hand_qcmd_sdk_deg` | 是 | 否 | 否 | SDK 线上调试 |
| `hand_feedback_sdk_rad` / `hand_feedback_modes` | 是 | 否 | 否 | SG100 原始反馈调试 |
| 遥测序号 / 数据龄 / 速率 | 是 | 否 | 否 | 链路诊断 |
| writer 积压 / 丢帧、采样抖动 | 是 | 否 | 否 | 运行诊断 |
| 相机设备时间戳 / 帧号 / 数据龄 | 是 | 否 | 否 | RAW 校验 |
| 深度 | 可选 | 否 | 否 | RGB-only 基线 |
| 派生的偏差 / dt / 频率 / 范数 | 否 | 否 | 否 | inspector 运行时计算 |

**派生量不落盘**，由 `inspect_vla_episode` 从保留的时间戳 / 序号实时计算并输出 mean / p50 / p95 / p99 / max：`arm_hand_state_skew_ns`、`arm_hand_action_skew_ns`、`state_action_dt_ns`、`action_next_state_dt_ns`、desired 与 effective 的 L2 与最大绝对差（rad）、臂命令 / 臂反馈 / 手命令 / 手反馈的 native 频率（仅 RAW）。当前不设最终的偏差拒绝阈值——还没有完整的真机训练就绪 episode，10 ms / 20 ms 之类的阈值没有依据；v1 只计算、报告并保存源时间戳，第一批真机 episode 之后按真实分布再定。`timestamp_relative_ns`、desired / effective 范数、重复的臂 / 手数组、回放专用文件同样不进入 Curated（完整的“不保存”清单见 `vla_curated_schema.FORBIDDEN_TRAJECTORY_KEYS`，有测试守护）。

Curated 的媒体按帧索引引用并去重：多个被接受的 transition 引用同一张 RAW RGB 源帧时只保存一份图像。

### 10.7 训练数据路径与就绪状态

本节是训练数据的权威索引（代码注释里称 “π0.5-AHFE Training Data Contract”，指的就是这一节）：目录、训练字段、字段语义与数据就绪状态都以本节为准。任何修改 RAW / Curated / 训练目录、训练字段、state / action 语义、17 维顺序或相机模态的代码变更，必须同步更新本节与 `data_collection/VLA_RAW_DATA_COLLECTION.md`（`sg100_teleop/tests/test_vla_curated_pipeline.py` 会核对本节里的路径、关节顺序、切片与状态说明）。

```text
RAW
recording/vla_raw/
│
│  完整的审计 / 回放来源（不可变的原始证据）
│
▼
CLEANING
│  build_curated_episode：校验 + 清洗 + 因果 transition 构建
▼
CURATED
recording/vla_curated/
│
│  Observation: 头部 RGB + 腕部 RGB + robot_qpos_17d_rad
│  Action:      robot_qcmd_17d_rad
│  Language:    language_instruction（metadata.json）
│
▼
ADAPTER — NOT IMPLEMENTED YET
│
▼
π0.5-AHFE DATASET
datasets/pi05_ahfe/ — NOT IMPLEMENTED YET
```

| 层 | 目录 | 状态 |
|---|---|---|
| 原始来源 | `recording/vla_raw/` | 已实现（schema v1–v4） |
| 清洗 / Curated | `recording/vla_curated/` | 已实现（curated v1，已定稿） |
| π0.5-AHFE Adapter | — | NOT IMPLEMENTED YET |
| 模型就绪数据集 | `datasets/pi05_ahfe/` | NOT GENERATED YET |

图中最下两行是本仓代码常量 `DEFAULT_MODEL_READY_DIR` 指向的路径：**这个适配器在本仓里没有实现**。现行的训练数据路径不经过它——数据工程仓从 RAW 直接导出 LeRobot v2.1 数据集（第 12 节），训练侧（`biyivla-pi05-openpi`）读取 `observation.state`（17 维实测状态）、`action`（17 维生效命令）、两路图像与任务指令。

训练字段的合同：

- **STATE = 真实的实测 canonical 状态**：RM65 真机反馈 + SG100 真机反馈经已验证的 `F_fb` 得到的 canonical 状态。
- **ACTION = 最终生效的后端命令**：`arm_qcmd_sent_rad` + `hand_qcmd_effective_canonical_rad` 的 17 维拼接。**禁止**默认用 `robot_desired_qcmd_17d_rad`（意图 / 来源）代替 action；它不进入训练，RAW 必须保留，Curated 第一版可选保留（`--include-desired`）。

**就绪状态**（以当前代码与实际数据为准）：早期两条 bring-up episode——H1（只有 D455）与 H2（AVP 仿真，v2 schema）——以及真机双臂手 episode，在下列条件真实满足之前都是 NOT TRAINING READY。全部 episode 处于这一状态的原因：

1. SG100 `F_fb = PENDING` → `hand_qpos_canonical_rad` 无法成立 → `robot_qpos_17d_valid = 0` → Curated 清洗拒绝全部 transition；
2. `hardware_execution = False`（没有可信的 backend 证明之前保守地写 False）；
3. H1 / H2 episode 是单头部相机、v1 / v2 schema（H2 的臂手 desired 分量字段存在，但缺 v3 的统一字段 `robot_desired_qcmd_17d_rad`——不是“H2 没有 desired”），且仿真路径没有真机后端的生效命令缓存（这是预期行为）。

NPZ 能成功生成不代表可训练；就绪状态只在对应条件真实满足后更新。H1 / H2 采集时 D405 腕部数据尚未纳入，真机双相机采集是之后才开始的。

### 10.8 数据集状态元数据

| 字段 | 含义 |
|---|---|
| `hardware_execution` | AVP 录制路径保守地写 False；没有可信的 backend 身份时绝不从图像 / 遥测猜成 True（G7 接管写出的 RAW 另按其来源契约如实记录） |
| `robot_telemetry_present` | episode 开始时遥测发布方是否在线 |
| `training_ready` | 是否通过完整的训练合同门槛 |
| `dataset_status` | 当前的隔离 / 发布状态；现为 `RAW_CAPTURE_QUARANTINED` |

camera-only 采图时机器人数组是 NaN 属预期。`training_ready = False` 可能只是 `F_fb` 尚未验证，不代表 Recorder 损坏。

## 11. 工位运动锁（同机运动仲裁）

同一台工作站上，本仓的遥操作与 OpenPI 的推理客户端都可能驱动同一台机器人。两个仓库共用 `sg100_teleop/control/station_authority.py`：运动入口使用固定路径 `/var/lib/biyi-motion/station-v1`（`lock` 与 `state.json`），与工作目录、用户环境变量和设备地址无关。

- 稳定 inode 的 `flock` 防止并发获得权限；fsync 后原子替换的状态绑定内核 `boot_id`、进程启动时刻与持有者。角色有 `avp`、`inference`、`maintenance`。
- **运动入口默认不取锁**（2026-12-24 起）：遥操数采（工作台与原生控制窗口）、`run_g7_takeover_check` 与 biyivla 推理客户端都不取锁；需要互锁时以各自的 `--station-lock` 显式取。维护类入口（`rm65_real` / `sg100_sdk_driver` 的直接入口，默认角色 `maintenance`）仍默认取锁。默认不取锁的代价：没有任何机制阻止两个程序同时驱动同一台机器人；不再检查重启，不再要求“手已停”的恢复流程；租约的 handoff 在放弃锁的进程里不可用。
- 本仓取锁的位置：`run_avp_arm_hand_sim` 的真机后端（`avp`，仅显式 `--station-lock` 时）、`rm65_real` 与 `sg100_sdk_driver` 的直接入口（默认 `maintenance`）。
- **取锁时要求工位已预置**：显式 `--station-lock` 而机器未预置时拒绝启动运动（`…/station-v1/lock is missing`）；预置由工位管理员完成，本仓没有自动初始化、自动解锁或现场恢复的按钮。重启后状态要求先做物理恢复。默认不取锁，无此要求。
- `run_g7_takeover_check`、遥操数采与 OpenPI 客户端的 `--station-lock` 是工位负责人的显式选择：取互锁，此后检查是否有其他发送方、是否重启、手是否已停。各自的 `--no-station-lock` 被接受、是空操作。
- 不要手工改动 `state.json`；恢复规程由工位负责人验收。

## 12. 跨仓接口

| 仓库 | 与本仓的关系 |
|---|---|
| `heymandex-vla-data-engineering`（分支 `Biyi`） | 消费本仓的 RAW v4（`raw/episode_XXXXXX.npz` + 媒体）；D2 清洗调用本仓的 `build_curated_episode.py`（操作台配置的 `avp_python` + `avp_root` 就是本仓的应用环境与仓库根）；来源契约 `source_contract` 三仓各存一份、逐字相同 |
| `biyivla-pi05-openpi`（fork `main`） | 真机客户端与推理控制台经 `--avp-root` 导入本仓的 `sg100_teleop`（驱动、相机、工位运动锁、手部重定向）；它的 G7 手部接管用本仓的校验器核对写出的 RAW，并复用本仓的标定与重定向链 |
| TestVLA（可选） | OpenPI 控制台里的 g05 模型；OpenPI 训练用的 task-1 划分文件 `split_manifest.json` 来自它 |

交接给数据工程仓的约定：一个批次目录下放 `raw/`（本仓写的 episode），由操作台声明为普通示教或真机 DAgger 数据后处理。

## 13. 常见问题

| 现象 | 原因与处理 |
|---|---|
| 按 A 后手立即停止 | 看最新的 `real_hardware_errors.jsonl`：`TRACKING_SPIKE`（目标变化超过 1 rad）、`PER_CYCLE_DELTA_EXCEEDED`（使能后相邻目标帧变化超过 0.20 rad）、`STALE_AVP_TRACKING`、`TRANSPORT_STALL` / `TRANSPORT_FEEDBACK_MISSING`、`UNEXPECTED_RX_MODE`、`CRC_STORM`。先按 D，重新确认跟踪与现场安全，再按 C 建新锚点，最后按 A。不要靠增大或删除安全阈值来掩盖故障 |
| 机械臂突然停止 | 看控制终端与 `real_hardware_errors.jsonl`：`target_stale`、`feedback_stale`、控制器错误（如 4109）、大跟随误差、网络断开或发送失败。先按 D，按控制器说明解除故障；不要连续按 A 强行恢复 |
| 日志 `Cannot normalize near-zero vector`、`target_pose rotation must have determinant +1 / be orthonormal` | 手部骨架暂时无效或姿态矩阵异常。把手放回可见区域并保持稳定；正在录制时先 `D → Off → N` 丢弃，恢复后从 C 重新开始 |
| MuJoCo 窗口里手不动但真机手在动 | 可能是窗口没有用有效的 canonical 反馈刷新，不能据此判断命令没发出去。以控制终端的 `SG100 command debug`、错误日志与遥测字段为准，先撤权再排查 |
| 相机掉帧或写入失败 | 检查 USB 带宽、磁盘空间、writer queue drop 与相机 age。正式 RGB 基线用 `--camera-modalities rgb`；不要靠复制上一帧或生成黑图填补缺失，异常 episode 丢弃重采 |
| Recorder 输入 `On` 被拒绝 | 见第 8.1 节 |
| `argparse: unrecognized arguments: --telemetry-publish` | 该参数属于控制端，不属于 Recorder；同时检查 Bash 续行反斜杠后有没有空格或又跟了参数 |
| Validator FAIL | 不要直接 `Y`。看 future timestamp、媒体数量、writer drop / error、schema 不匹配与 sentinel；用 inspector 复查 |
| `Hand canonical qpos invalid` | `F_fb` 待验证时的预期现象。可以看原始的 `hand_feedback_sdk_rad`，但不能用作 canonical 训练状态 |
| H2 / 仿真里 effective17 全是 NaN | 仿真后端没有正式的生效命令缓存，属预期；看 desired17，禁止用 desired 冒充 effective |
| camera-only 时 robot valid 比例为 0 | 预期：`--telemetry optional` 要求机器人数组为 NaN、valid 为 False |
| 请求 100 Hz 遥测，实际只有 50–60 Hz | 发布受调用方循环限制。看有效频率、age 与 gap；30 Hz 数据集不要求另建 100 Hz 控制线程 |
| 控制端提示先运行 `calibrate_avp_hand` | 校准文件不存在或路径不对；按第 7.1 节标定，或用 `--calibration` 指向已有的文件 |
| `…/station-v1/lock is missing` | 本机没有预置为运动工位，由工位管理员预置；见第 11 节 |
| 网页提示“本条请先按 C 建立锚点” | 每条数据都要先 C 再 A |
| 网页提示跟踪或锚点已失效，不能直接 I 重录 | 先 D → 丢弃本条 → 复原场景 → C → A |
| `rs-enumerate-devices: command not found` | 先 `command -v rs-enumerate-devices`，再查 librealsense2 安装目录是否在 PATH；不要因 PATH 重装 SDK |
| `pyrealsense2` 导入错误 | 确认用的是应用环境的解释器；检查 `PYTHONPATH`、安装位置与 Python ABI |
| 接入左手 G7 手套报错 | 当前机械手与标定配置为右手，左手明确拒绝 |

## 14. 离线验证

全部不连接机器人。在仓库根目录、应用环境里运行；测试临时目录放在树外：

```bash
# 工作台：Flask API、录制 / 重录 / 保存、JPEG 预览、回放帧、参考图、状态门、停止顺序、IPC 超时
.venv/bin/python -m pytest -p no:cacheprovider --basetemp=<树外目录> sg100_teleop/tests/test_collection_workbench.py -q
# 手部标定、抓握模式、工位运动锁、数据管线（含对本文件数据合同的核对）
.venv/bin/python -m pytest -p no:cacheprovider --basetemp=<树外目录> \
  sg100_teleop/tests/test_hand_calibration.py sg100_teleop/tests/test_grasp_mode.py \
  sg100_teleop/tests/test_station_authority.py sg100_teleop/tests/test_vla_curated_pipeline.py -q
# 整套（USDZ 合同测试另在 USDZ 环境里跑）
.venv/bin/python -m pytest -p no:cacheprovider --basetemp=<树外目录> sg100_teleop/tests -q
.venv_usdz/bin/python -m pytest -p no:cacheprovider --basetemp=<树外目录> \
  sg100_teleop/tests/test_avp_mujoco_usdz_contract.py sg100_teleop/tests/test_demo_scene_usdz_contract.py -q
```

`test_vla_curated_pipeline.py` 把本文件当作数据合同的对照：默认路径、17 维关节顺序（第 10.4 节）、臂 / 手切片（第 10.4 节）、训练数据索引（第 10.7 节）、native 速率的说明（第 10.5 节）、保留键（第 6.7 节）与“C / A 不是录制开始”（第 6.4 节）都要与代码一致——改这些内容时同步改本文件。

`sg100_teleop/tests` 整套在这台笔记本上不是全绿：一部分测试依赖真实设备、RealSense、特定的资产路径或 `<仓库根>/.venv` 这个解释器路径，属于环境差异而不是回归——改动前后按失败的测试名逐项对比。工作台的离线演示（第 5.1 节的 `--demo`）用来人工检查页面交互与保存流程。仓库的 CI 只在 `docs/build/html/**` 变化时部署 Sphinx 文档，不跑测试与 lint。

## 15. 保留的其他文档

以下文档各有明确的用途，继续随仓保留（路径相对仓库根目录）：

- 合同规范：`sg100_teleop/data_collection/VLA_RAW_DATA_COLLECTION.md`（RAW v4 的 schema、校验器与录制边界）、`sg100_teleop/data_collection/ARM_HAND_DATA_CONTRACT_V1.md`（17 维合同）。
- RM65 真机接入：`sg100_teleop/RM65_real_v3_2.md` 是 v3.2 的原理与实施依据；`sg100_teleop/REAL_RM65_MIGRATION.md`（v1）、`sg100_teleop/RM65_真机迁移方案_修订版_v2.md`（v2）、`sg100_teleop/RM65_real_v3.md`（v3）与 `sg100_teleop/RM65_real_进度与测试指南.md` 作为历史保留（其中的 `README.md:行号` 指的是原包内手册，见 `git show 2e7c33c:sg100_teleop/README.md`）。
- SG100 驱动：`sg100_teleop/SG100_LATEST_SDK_INTEGRATION.md`（最新 SDK 驱动集成的权威说明）、`sg100_teleop/SG100_REAL_HARDWARE_VALIDATION.md`（受限后端的验证命令与证据）。
- 技术交接与审计：`sg100_teleop/SG100_AVP_REAL_CONTROL_HANDOFF.md`、`sg100_teleop/SG100_MODE7_FEEDBACK_SEMANTICS_AUDIT.md`、`sg100_teleop/SG100_POSITION_DOMAIN_FINAL_AUDIT.md`、`sg100_teleop/data_collection/REAL_DATA_V1_VALIDATION.md`。
- 资产说明：`sg100_teleop/assets/rm65_sg100/mjcf/DEMO_SCENES.md`、`sg100_teleop/assets/rm65_sg100/mjcf/AVP_DEMO_V2_CHECKLIST.md`、`sg100_teleop/assets/rm65_sg100/scanned_objects/SELECTION.md`、`sg100_teleop/assets/rm65_sg100/scanned_objects/THIRD_PARTY.md`（第三方扫描资产的许可与来源）。
- 上游 VisionProTeleop 的文档：`docs/source/*.rst`（Sphinx）、`docs/how_to_install.md`（Vision Pro 端安装）、`docs/benchmark.md`（延迟基准）、`examples/README.md`、`infrastructure/signaling-server/README.md`（远程模式的信令服务器），以及 `Tracking Streamer/`、`Tracking Viewer/` 两个 iOS 工程里各自的说明。

## License and copyright / 许可与版权

Copyright © 2026 Hangzhou HeymanDex Technology Co., Ltd., for material the company owns, subject to existing valid licenses.

This repository has mixed licensing; see [LICENSE](LICENSE) for scope and the [original VisionProTeleop MIT license](LICENSES/MIT-VisionProTeleop.txt), preserved verbatim with Younghyo Park's copyright. Upstream, third-party and previously licensed material retains its applicable terms; see [THIRD_PARTY.md](THIRD_PARTY.md).

Company-owned material separately identified as proprietary and not already covered by a valid license is reserved: public access grants no additional open-source permission. Written authorization is required except where existing licenses, applicable law or GitHub terms permit otherwise, including GitHub public viewing/forking rights. This does not revoke MIT grants or make prior releases proprietary. **Company/legal review is required to establish the scope of earlier contributions released under the root MIT license, including GitHub Terms §D.6; no existing code file is newly classified as restricted by this notice.** The shared `source_contract.py` and its existing valid MIT/Apache grants remain unaffected.

Company trademarks, CAD, datasets, weights and SDK assets are separate from software-license grants; no new asset rights are granted and existing rights remain valid.
