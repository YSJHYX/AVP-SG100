# AVP-SG100 真机数采操作文档

网页操作入口与启动方式见 [本机数采工作台](web_ui/README.md)。以下保留原生双终端操作方式。

本文面向遥操作 RM65-B 机械臂与 SG100 灵巧手的现场数采人员。本文覆盖两种输入组合：

- **Vision Pro**：手腕跟踪控制机械臂，手部跟踪控制 SG100；
- **Meta Quest 3 + G7 手套**：Quest 右手控制器控制机械臂，右手 G7 数采手套控制 SG100。

机械臂输入源由 `--arm-source {avp,meta}` 选择，手部输入源由 `--hand-source {avp,g7}` 选择；任一路使用 Vision Pro 时必须提供 `--ip`。

正式数采采用两个独立进程：

- 控制端：接收跟踪输入，计算机械臂 IK 和手部重定向，驱动真机，并发布只读遥测；
- 数采端：采集 D455 头部相机、D405 腕部相机和机器人遥测，按 30 Hz 写入 RAW episode。

数采端不会连接或控制机器人。`On` 只开始录制，真正的真机运动授权仍由 MuJoCo 窗口中的 `A` 键控制。

## 1. 标准操作顺序

正式 Stage-1 episode 推荐在控制链和任务初始状态准备完成后再开始录制：

```text
设备与遥测 READY → C → 等待稳定 → A → 确认 MODE7 confirmed → 确认任务初始状态 → On → 执行任务 → D → 等待稳定 → Off → Y/N/Reset
```

各步骤含义：

1. `C`：在 MuJoCo 窗口建立相对锚点。两路输入都有效时才会被接受，否则被忽略并打印 `[TRACKING]` 状态；
2. 等待稳定：保持手腕和手势不动 1～2 秒，终端应显示 `TELEOP STATE: TELEOP_ACTIVE`；
3. `A`：再次确认现场安全后，在 MuJoCo 窗口授权真机运动。双真机模式下 `A` 不会立即使能，而是先向 SG100 发送 MODE7 零输出恢复帧，等收到新的有效 MODE7 反馈后再同时启用机械臂和手，终端依次出现：

   ```text
   [REAL] MODE7 resume requested; waiting for feedback before both devices enable
   [REAL] MODE7 confirmed; arm and hand enabled
   ```

   若出现 `[REAL] resume failed: ...`，双方保持停止，按第 8.3 节处理；

4. 确认任务初始状态：控制链、机器人和任务物体均已准备好；
5. `On`：在 Recorder 终端开始本条 episode；
6. 执行任务：完成一次完整操作；若需放弃当前片段，先停止遥操、复原场景，再用 `I` 丢弃并重录；
7. `D`：撤销真机运动授权。手部进入无驱动力的 MODE_NULL，机械臂缓停；
8. 等待稳定：保留任务结束后的静止状态 0.5～1 秒；
9. `Off`：在 Recorder 终端停止并验证本条数据；
10. `Y/N/Reset`：根据报告保存、丢弃或丢弃并清空采集缓存。输入 `Y` 后再确认是否为 DAgger 数据：`d/D` 表示是，回车或 `N/n` 表示否，随后保存。

正式录制期间不要再次按 `C`，避免把坐标重建过程写入任务轨迹。网页工作台在录制和待确认期间会锁定 `C`。
若曾在 `C/A` 等准备操作前就输入 `On`，D2 会基于 action / telemetry validity 正确裁除缺少完整 17D action 证据的 preparation 数据。调整顺序是为了减少无效 RAW pre-roll，让 episode 边界更贴近真实任务边界。

Meta Quest 3 作为机械臂输入时，机械臂默认不跟随；按 Quest 右手柄 `B` 后才开始跟随（见第 4.3 节）。

## 2. 设备与网络

### 2.1 设备清单

- 跟踪输入（按组合选择）：
  - Apple Vision Pro，运行 Tracking Streamer；
  - Meta Quest 3，右手 Touch 控制器在头显追踪范围内；运行 Unity 的电脑打开 `RealmanRM65B_VR_Teleop/VR-Teleop` 的 `Main` 场景并进入 Play，发送端监听 TCP `5555`；
  - 右手 G7 数采手套及厂商 G7 SDK（ABI 4，Windows x64 或 Linux x64）。当前机械手与标定配置均为右手，接入左手套会报错；
- RM65-B 机械臂，当前控制器地址 `192.168.1.18:8080`；
- SG100 灵巧手，当前串口 Linux 为 `/dev/ttyUSB0`，Windows 示例为 `COM11`，波特率 1,000,000；G7 与 SG100 必须使用不同的串口；
- SG100 厂商 SDK：`--hand-sdk-dir` 或环境变量 `SG100_SDK_DIR`，否则依次查找仓库同级的 `SG100_SDK_Publish` 和 `~/SG100_SDK_Publish`；
- Intel RealSense D455 头部相机；
- Intel RealSense D405 腕部相机；
- 可随时触达的物理急停；
- 足够的磁盘空间。

### 2.2 各入口的运行平台

| 入口 | 平台 | 原因 |
|---|---|---|
| Recorder `sg100_teleop.data_collection.run_vla_raw_recorder` | Linux / POSIX | 依赖 `termios`、`tty` 读取终端按键 |
| 网页工作台真机路径 `sg100_teleop.web_ui` | Linux | 真机准备设备时依赖 `fcntl` 工位锁 |
| Meta 手柄标定 `sg100_teleop.calibration.calibrate_meta` | Windows PowerShell | 依赖 `msvcrt` 读取键盘 |
| 控制端 `sg100_teleop.sim.run_avp_arm_hand_sim`、`sg100_teleop.run_hand_teleop` | Windows / Linux | — |

因此 Meta + G7 组合的正式数采：标定在 Windows 上完成（或沿用仓库内已保存的标定文件），控制端与 Recorder 在 Linux 工作站运行，`--meta-ip` 填 Unity 主机的局域网地址。

Conda 环境名随工作站而异：Linux 工作站沿用 `avp_sg100`；Windows 按 `avp-sg100-venv.yaml` 创建的为 `avp-sg100`。以下命令分别使用对应名称，请以实际环境名为准。

### 2.3 启动前检查

进入项目并激活环境：

```bash
cd /home/khan/AVP-SG100
conda activate avp_sg100
```

确认关键 Python 依赖：

```bash
python -c "import mujoco, numpy, pyrealsense2; print('environment OK')"
```

查询 RealSense 序列号：

```bash
rs-enumerate-devices -s
```

记录 D455 和 D405 的实际序列号。不要把示例序列号直接用于另一台工作站。

确认 SG100 串口：

```bash
ls -l /dev/ttyUSB0
ls -l /dev/serial/by-id/
```

Windows 上核对 G7 与 SG100 串口：

```powershell
Get-PnpDevice -PresentOnly -Class Ports | Select-Object FriendlyName
```

确认网络：

```bash
ping -c 2 192.168.1.18
ping -c 2 192.168.2.190
```

现场还必须人工确认：

- 机械臂、手和相机安装牢固；
- SG100 已安装时使用 `sg100_attached` 工具配置；
- 工作空间无人，线缆不会被机械臂拉扯；
- 物理急停有效且操作员能够立即触达；
- 任务物体位于预定初始位置；
- AVP 电量、相机连接和磁盘空间足够完成本轮采集；
- 第 3 节的标定文件已存在且对应当前操作员与工位布置。

## 3. 标定

### 3.1 标定文件一览

控制链涉及三类相互独立的标定，产物与用途不同，不能互相替代：

| 标定 | 工具 | 产物 | 作用 | 加载方式 |
|---|---|---|---|---|
| 人手特征归一化 | `sg100_teleop.calibration.calibrate_avp_hand` | `sg100_teleop/config/avp_right_calibration.yaml` | 把人手特征的 neutral / active 端点归一化后再重定向到 SG100 | 控制端 `--calibration`，默认即此文件 |
| Meta 手柄 XYZ 方向 | `sg100_teleop.calibration.calibrate_meta` | `sg100_teleop/config/vr_position_calibration.json` | Quest 手柄相对位移映射到 RM65 基坐标 | `--arm-source meta` 时自动加载；`--meta-calibration <路径>` 指定其他文件 |
| G7 个人手型 | `sg100_teleop.calibration.calibrate_g7` | 个人手型 `.bin` | 厂商 SDK 的个人手型，影响手套关节解算 | `--glove-profile <文件>` |

每次遥操作按 `C` 建立的锚点是运行期相对锚点，与上述标定文件无关。

### 3.2 人手特征归一化标定（Vision Pro）

所有手部输入都经同一份特征归一化 YAML 重定向；默认加载 `avp_right_calibration.yaml`。更换操作员、手型差异明显或重定向手感异常时重新采集：

```bash
cd /home/khan/AVP-SG100
conda activate avp_sg100

# 建议先另存核对，避免直接覆盖默认文件
python -m sg100_teleop.calibration.calibrate_avp_hand \
  --ip <AVP_IP> \
  --output sg100_teleop/config/avp_right_calibration_<操作员>.yaml
```

Windows PowerShell 下在 `python` 后加 `-X utf8` 以正常显示中文提示。可选参数：`--duration` 每姿态采样时长（默认 1.5 秒）、`--hz` 跟踪采样频率（默认 60）、`--countdown` 采样前倒计时（默认 2 秒）；`--hand` 当前只支持 `right`。

操作步骤：

1. 程序连接 Vision Pro 后依次采集 10 个姿态：`neutral`、`thumb_opposition`、`thumb_abduction`、`thumb_distal_negative`、`thumb_distal_positive`、`index_adduction_negative`、`index_adduction_positive`、`finger_flexion`、`finger_distal_flexion`、`little_outward`；
2. 每个姿态终端打印动作说明，摆好姿势后按回车，倒计时结束后采样；
3. 每姿态有效帧须不少于 `max(20, 采样帧数的一半)`，否则报错退出，检查手是否完整进入视野后重做；
4. 10 个姿态完成后自动检查双向端点 `thumb_distal` 与 `index_adduction`：每个端点相对 neutral 的跨度须不小于 0.02 rad 且不小于 5 倍鲁棒噪声，两个端点须落在 neutral 两侧；
5. 检查失败时只定向重采相关姿态（最多 3 次）。仍失败则不生成、不覆盖 YAML，按终端打印的原因调整动作方向和幅度后重做。

动作要点：neutral 是自然放松、可轻微弯曲的手型，不要刻意伸直也不要握拳；端点动作要舒适、可重复，不要做到生理极限；`index_adduction_negative` 是食指向拇指侧张开，`positive` 是向中指靠拢。

核对无误后，把文件放到默认路径，或在启动控制端时加 `--calibration <YAML>`。

### 3.3 Meta 手柄 XYZ 方向标定（Windows）

`--arm-source meta` 启动时自动加载 `vr_position_calibration.json`，终端打印 `Meta XYZ calibration` 路径、拟合误差和方向矩阵。矩阵只作用于相对位移，比例固定 1:1；腕部旋转、G7 手部映射和每次 `C` 锚点独立处理。

更改 Quest 边界、重置 XR 原点或调整操作者与机械臂的相对朝向后，建议重新标定。

前提：

- Unity `Main` 场景处于 Play，Console 显示等待连接；
- 戴上头显并唤醒实体右 Touch，Quest Link 已从裸手切回控制器；
- 退出其他占用 Unity 的遥操作和仿真程序。标定程序只连接 Unity，不连接机器人或 G7；
- 在交互式 PowerShell 中运行（程序依赖控制台键盘读取）。

```powershell
conda activate avp-sg100
python -X utf8 -m sg100_teleop.calibration.calibrate_meta --meta-ip 127.0.0.1 --meta-port 5555
```

操作步骤：

1. 终端出现 `Meta=OK` 后，把手柄放在便于重复找到的原点，按 `Enter`，保持静止直到采完 40 帧；
2. 从该原点沿 **RM65 基坐标系** 的 `+X` 移动 10～15 cm，保持静止后按 `Enter`，等提示成功后再移动；
3. 每次先回到同一原点，依次沿 `+Y`、`+Z` 重复；
4. 全程只移动手柄，无需按手柄 `B`；
5. 检查显示的矩阵和拟合误差，按 `Y` 保存并退出，`R` 重做，`Esc` 取消。

采样要求与常见失败提示：

| 提示 | 原因与处理 |
|---|---|
| `采样失败：手柄移动或抖动过大` | 40 帧内 RMS 须 ≤ 3 mm、最大偏差 ≤ 8 mm；握稳后重按 `Enter` |
| `采样不合格：相对最初原点的距离…过短/过长` | 轴向点距原点须在 8～25 cm，推荐 10～15 cm |
| `标定质量检查失败` | 三轴两两夹角须在 75°～105°、构成右手系、单轴拟合误差 ≤ 12° 且 RMS ≤ 8°；旧标定不会被改动，重新采样 |
| `跟踪中断，已清除本轮样本。` | 采样过程中手柄丢失追踪，本轮作废，从头开始 |
| `请等到 Meta=OK 再按 Enter。` | 手柄未被追踪或 Unity 连接断开 |

保存采用原子替换，只有 `Y` 保存成功才会覆盖当前文件。可用 `--output <路径>` 另存，启动遥操作时加 `--meta-calibration <路径>` 读取。标定文件缺失或与当前 Unity 发送端不兼容时，控制端会在连接真机前退出并提示重新标定。

保存后先按第 4.3 节的仿真命令核对三个方向，再连接真机。

### 3.4 G7 个人手型标定

G7 的 SDK 手型标定调用厂商接口，依次采集手势并把个人手型写入 BIN。使用前退出占用手套串口的其他程序。

```powershell
conda activate avp-sg100
python -X utf8 -m sg100_teleop.calibration.calibrate_g7 `
  --glove-port COM9 --glove-profile .\recording\g7_right_profile.bin --mode general
```

```bash
python -m sg100_teleop.calibration.calibrate_g7 \
  --glove-sdk-dir /home/khan/G7_sdk_1.2.8.7_linux_x86_64 \
  --glove-port /dev/ttyACM0 \
  --glove-profile /home/khan/AVP-SG100/recording/g7_right_profile.bin \
  --mode general
```

- `--mode general`（默认）：依次采集平放张开、握拳静止、反复握拳、拇指活动；
- `--mode pinch`：对指标定，依次用拇指贴合食指、中指、无名指、小指指尖；要求同一 BIN 已完成普通标定；
- `--mode both`：先普通再对指。每个成功阶段都会保存，后一阶段失败或取消不影响已保存的阶段。

终端显示 SDK 的倒计时、采集进度、重采原因（同一段最多采 3 次）和计算进度（可能需要几分钟）。按提示做出对应手势并保持静止。`Ctrl+C` 取消并等待程序释放串口。只接受右手 G7。

SDK 目录：`--glove-sdk-dir` 优先于环境变量 `G7_SDK_DIR`；均未设置时 Windows 默认 `%USERPROFILE%\Desktop\G7_sdk_1.2.8_windows_x86_64`，Linux 默认 `~/G7_sdk_1.2.8.7_linux_x86_64`。目录可指向 SDK 根目录、`lib` 目录或运行库文件本身。

标定完成后，在遥操作命令中追加：

```bash
--glove-profile /home/khan/AVP-SG100/recording/g7_right_profile.bin
```

### 3.5 两层标定的区别

**G7 个人手型 BIN 与人手特征归一化 YAML 是两层标定。** `calibrate_g7` 不生成归一化 YAML，也不替换默认的 AVP 端点。仓库中的 `config/g7_right_calibration.yaml` 是从 AVP 端点复制而来的初步基线（`calibration_status: preliminary_avp_baseline`），并未在 G7 上单独测量；G7 的骨架与掌骨近似会影响归一化端点，已有 AVP 标定不保证在 G7 上有相同的中立和满量程效果。需要 G7 专用端点时，按第 3.2 节的同一 schema 另行采集，并用 `--calibration <YAML>` 指定。

## 4. 启动正式数采

使用两个终端。建议先启动 Recorder，使相机和 UDP 接收端先进入等待状态，再启动控制程序。

### 4.1 终端 1：Recorder

将 `<D455_SERIAL>`、`<D405_SERIAL>` 和任务指令替换为本次实际值：

```bash

conda activate avp_sg100

# 空气炸锅任务
python -m   sg100_teleop.data_collection.run_vla_raw_recorder   --telemetry 127.0.0.1:5560   --required-cameras head,right_wrist   --camera-modalities rgb   --head-serial 333422300281   --wrist-serial 262622274076   --instruction "Pull the inner basket out of the air fryer and place it on the table."   --output-dir recording/vla_raw   --hz 30


# 电机支撑件任务
python -m   sg100_teleop.data_collection.run_vla_raw_recorder   --telemetry 127.0.0.1:5560   --required-cameras head,right_wrist   --camera-modalities rgb   --head-serial 333422300281   --wrist-serial 262622274076   --instruction "Place the motor support bracket into the fixture."   --output-dir recording/vla_raw   --hz 30
```

启动成功后应看到：

```text
HEAD D455: READY
CAMERA MODALITIES: rgb
WRIST D405: READY
Robot telemetry: WAITING (On 会执行 alive 检查)
DUAL CAMERA SYNCHRONIZATION: HOST MONOTONIC SOFTWARE ALIGNMENT
STATE: READY
READY (输入 On):
```

默认情况下 D455 和 D405 都只使用 RGB。若研发任务需要保留深度，显式增加：

```bash
--camera-modalities rgb,depth
```

深度数据是对齐到彩色图的原始 Z16 `uint16` PNG，会明显增加 USB、CPU、磁盘和写入压力。

Recorder 命令与输入源无关：Vision Pro 或 Meta + G7 控制端都发布同一份遥测，Recorder 不需要改动。

### 4.2 终端 2：Vision Pro 真机控制与遥测

```bash

conda activate avp_sg100

python -m sg100_teleop.sim.run_avp_arm_hand_sim     --calibration sg100_teleop/config/avp_right_calibration.yaml   --usdz sg100_teleop/assets/rm65_sg100/usdz/rm65_sg100_realworld_teleop_compat.usdz --wrist-roll-ik   --arm-backend real   --arm-ip 192.168.1.18   --arm-safety-profile 10   --arm-tool-profile sg100_attached   --hand-backend real   --hand-port /dev/ttyUSB0 --origin_position true --telemetry-publish 127.0.0.1:5560   --telemetry-publish-hz 100   --verbose  --ip 192.168.2.106
```

说明：

- `--origin_position` 默认 `true`，不改变原有流程：双真机连接成功后先设置机械手初始姿态（`thumb_j2 = -31°`，其余关节 `0°`），再让机械臂以 25% 规划速度回到配置的初始关节位置（J1–J6 ≈ `[2.867, -105.170, 123.329, -10.844, -95.298, -73.636]°`）；启动前务必确认路径和工作区安全；
- 如不希望机械臂、机械手回初始位置，将参数改成 `--origin_position false`（也接受 `--origin-position false`）。这会同时跳过两者的启动位置指令，连接、反馈读取和后续 `C/A` 授权不变；它不是断电或主动锁定当前位置；
- 后续遥操作仍需先按 `C` 建立锚点，再按 `A` 授权；
- `--telemetry-publish` 是正式 VLA 数采必需参数；
- `--arm-joint-compare` 只增加 2 Hz 只读诊断日志（`arm_joint_comparison.jsonl`），可用于核对 MuJoCo、反馈和实际下发角度；
- `arm_not_moving` 自动停止默认关闭，但反馈超时、目标超时、控制器故障和大跟随误差保护仍然有效；
- 手部首条有效命令不执行单周期变化检查；后续命令受 0.20 rad 单周期变化、1 rad 跟踪突变和 4 rad/s 速度限制；
- 手部真机 allowlist 默认包含全部 11 个关节，可用 `--sg100-real-joints index_j3 ...` 收窄。注意 `README.md` 的安全状态表仍写着“仅 `index_j3` 已验证、J7 隔离”，与当前代码默认值不一致；是否收窄按现场安全规程决定；
- 不要在正式数采时临时改变 `attach`、关节映射、滤波、follow 模式或安全参数。

### 4.3 终端 2：Meta Quest 3 + G7 真机控制与遥测

#### Windows x64 直接启动（PowerShell）

从仓库根目录运行。保留厂商 SDK 的完整目录结构（G7 含 `lib\hand_runtime.dll` 及同目录依赖；SG100 含 `lib\hand_runtime.dll`、依赖 DLL 和 `param`）。以下假设 Unity 在本机，G7 为 `COM9`，SG100 为 `COM11`，请先在设备管理器核对。

```powershell
conda activate avp-sg100
Get-PnpDevice -PresentOnly -Class Ports | Select-Object FriendlyName
$env:G7_SDK_DIR = "$env:USERPROFILE\Desktop\G7_sdk_1.2.8_windows_x86_64"
```

先用右手 G7 和 Quest 驱动 MuJoCo，检查位置、方向和跟随响应，并核对第 3.3 节标定的三个方向。此命令只连接输入设备，不动真机：

```powershell
python -X utf8 -m sg100_teleop.sim.run_avp_arm_hand_sim `
  --arm-source meta --meta-ip 127.0.0.1 --meta-port 5555 `
  --hand-source g7 --glove-port COM9 `
  --arm-backend sim --hand-backend sim --wrist-roll-ik
```

关闭仿真后，确认 RM65 控制器 IP 和工作区安全，再连接真机：

```powershell
python -X utf8 -m sg100_teleop.sim.run_avp_arm_hand_sim `
  --arm-source meta --meta-ip 127.0.0.1 --meta-port 5555 `
  --hand-source g7 --glove-port COM9 `
  --arm-backend real --arm-ip 192.168.1.18 `
  --arm-safety-profile 10 --arm-tool-profile sg100_attached `
  --hand-backend real --hand-port COM11 `
  --wrist-roll-ik --origin-position false
```

已采集 G7 个人手型的，追加 `--glove-profile <BIN>`。首次启动如需重编译 SG100 封装，须安装 MSVC x64 C++ Build Tools。

#### Linux（与 Recorder 同机数采）

```bash
conda activate avp_sg100

python -m sg100_teleop.sim.run_avp_arm_hand_sim \
  --arm-source meta --meta-ip <UNITY_IP> --meta-port 5555 \
  --hand-source g7 --glove-port /dev/ttyACM0 \
  --glove-profile recording/g7_right_profile.bin \
  --wrist-roll-ik \
  --arm-backend real --arm-ip 192.168.1.18 \
  --arm-safety-profile 10 --arm-tool-profile sg100_attached \
  --hand-backend real --hand-port /dev/ttyUSB0 \
  --origin_position false \
  --telemetry-publish 127.0.0.1:5560 --telemetry-publish-hz 100 --verbose
```

两路都不使用 Vision Pro 时不需要 `--ip`，也不需要 `--usdz`。Meta 标定文件由 Windows 标定后随仓库带来，或用 `--meta-calibration` 指定。

#### 操作要点

- 等终端出现 `WAITING_FOR_NEUTRAL_CONFIRM` 后，保持中立姿态，在 MuJoCo 窗口按 `C`；等到 `TELEOP_ACTIVE` 再按 `A`，等待 `MODE7 confirmed`；
- Quest 右手柄的 `B` 开始跟随机械臂，手柄的 `A` 仅暂停机械臂跟随。暂停期间沿原周期发送最后一个机械臂目标并继续记录遥测，G7 继续控制手；恢复时以当前手柄姿态接续保持的位置；
- 若需让手柄 `B` 键在暂停与恢复间切换，可对参考项目应用补丁后重新进入 Unity Play 或重新构建：

  ```bash
  git -C /home/khan/RealmanRM65B_VR_Teleop apply \
    /home/khan/AVP-SG100/sg100_teleop/integrations/quest3_b_toggle.patch
  ```

- 停在 `WAITING_FOR_TRACKING` 时查看终端 `[TRACKING]` 行（状态码见第 8.7 节）。两路都有效才能标定；输入无效时提前按下的 `C`、`A` 不会排队执行；
- 跟踪超时（控制端默认 `--tracking-timeout 5` 秒）后锚点失效，恢复跟踪需要重新 `C` 和 `A`；`real_hardware_errors.jsonl` 的 `TRACKING_TIMEOUT` 事件在 `details.input_status` 中记录两路状态；
- G7 入口在启动时关闭厂商 SDK 的指尖捏合优化并回读确认，捏合协调由项目自身的 retargeter 完成；设置失败会中止启动；
- 臂手一体程序使用不带 G7 专用参数的 retargeter：第 4.4 节仅手部入口中的 `thumb_j2` 基础映射反向与 `index_j1`、`little_j1` 固定为 0 在此**不生效**，手部姿态以本程序的实际表现为准。

### 4.4 仅控制 SG100（不连接机械臂）

调试手套或手部重定向时可跳过 MuJoCo，直接控制 SG100。此入口不连接 RM65、不加载 IK、不上传 AVP 场景，也不发布遥测，不能用于臂数采。

```bash
conda activate avp_sg100
python -m sg100_teleop.run_hand_teleop \
  --hand-source g7 \
  --glove-sdk-dir /home/khan/G7_sdk_1.2.8.7_linux_x86_64 \
  --glove-port /dev/ttyACM0 \
  --no-mujoco \
  --hand-backend real \
  --hand-sdk-dir /home/khan/SG100_SDK_Publish \
  --hand-port /dev/ttyUSB0 \
  --verbose
```

在同一个终端输入命令，**每条命令后按回车**：`C` 缓存当前 retarget 目标作为零输出锚点，`A` 启用控制，`D` 撤销控制并恢复被动输出，`E` 锁存停止直到重启，`Q` 退出。支持大小写、全角字母，可一次输入 `C A` 后回车。

看到 `TRACKING_READY_PRESS_C` 表示输入已有效但尚未输出。`C` 成功显示 `Command 'C': ANCHORED_ZERO_OUTPUT`，`A` 成功显示 `Command 'A': ENABLED`；`--verbose` 下每 0.5 秒打印一次控制状态。真机日志写入 `recording/hand_<时间>/real_hardware_errors.jsonl`。

G7 模式下 `index_j1`、`little_j1` 固定为 0，`thumb_j2` 的基础映射在 teleop 区间内反向；AVP 模式保持原方向。默认以 100 Hz 下发（`--control-hz`），`--tracking-timeout` 默认 0.1 秒。只检查手套与 retarget 输出时把 `--hand-backend real` 改为 `dry-run` 并去掉 `--hand-port` / `--hand-sdk-dir`，此时不会打开 SG100。

### 4.5 网页工作台

Linux 工作站可用网页统一完成准备设备、建立锚点、启用遥操、录制、回放与保存：

```bash
cd /home/khan/AVP-SG100
conda activate avp_sg100
python -m sg100_teleop.web_ui
```

浏览器打开 `http://127.0.0.1:8090`（`--port` 更换）。在「工位设置」中为机械臂选择「Meta Quest 3」并填写 Unity 主机地址与 TCP 端口，为手部选择「G7 数采手套」并填写手套串口。工位配置保存在 `recording/ui/station.json`。控制端参数由工作台固定生成：`--calibration sg100_teleop/config/avp_right_calibration.yaml`、真机双后端、`--wrist-roll-ik`、`sg100_attached`、安全 profile 10、遥测 `127.0.0.1:5560`；需要其他参数时改用原生终端。

详细界面说明见 [本机数采工作台](web_ui/README.md)。第 5.7、5.8 节的归位与 DAgger 初始姿态只在网页工作台提供。

## 5. 单条 Episode 操作

### 5.1 建立锚点

1. 戴上头显并进入场景（Vision Pro 保持手部骨架和手腕跟踪连续；Quest 手柄置于可追踪范围；G7 抬手离开桌面并活动五指）；
2. 确认终端已出现 `TELEOP STATE: WAITING_FOR_NEUTRAL_CONFIRM`；
3. 将机械臂、灵巧手和任务物体置于预定初始状态；
4. 手腕和手势保持稳定，在 MuJoCo 窗口按 `C`；
5. 等待终端出现 `TELEOP STATE: TELEOP_ACTIVE` 和 `Neutral wrist and runtime hand anchors captured from the same frame.`；双真机时还会打印 `[REAL-HAND] C anchor cached with MODE7 zero output; A still required`；
6. 继续保持稳定 1～2 秒。

`C` 只是相对遥操作锚点，不是机械零位，也不会让真机回零。

两路输入任一无效时 `C` 被忽略并打印 `已忽略 C，等待臂、手输入都有效后请重新按 C。`；双真机模式下按 `C` 会先撤销已授予的真机授权，处于使能状态时按下会停机。网页工作台录制中禁止 `C`。

### 5.2 启用遥操

人工再次确认工作区安全后，在 MuJoCo 窗口按 `A`。双真机模式下的顺序是：

1. 撤销现有授权，用最后已接受的 SDK 目标发送一帧 MODE7 零输出恢复指令；
2. 等待这之后到达的新的有效 MODE7 反馈（11 个关节均为模式 7，且未超过反馈停滞阈值）；
3. 反馈确认后同时启用机械臂与手，打印 `[REAL] MODE7 confirmed; arm and hand enabled`。

等待期间双方都不运动。超过 0.5 秒未确认、跟踪或锚点失效、手部故障或串口断开时，双方保持停止并打印 `[REAL] resume failed: ...`。`D` 可取消等待中的启用，迟到的反馈不会重新启用。启用后若任一侧因安全保护停止，另一侧也会停止。

`A` 被忽略时的提示：

| 终端提示 | 原因 |
|---|---|
| `[REAL] 已忽略 A，手部急停已锁存。` | 曾按 `E`，需重启控制端 |
| `[REAL] 已忽略 A，请等待臂、手跟踪恢复并确认 C 标定已完成。` | 输入暂时无效或已超时 |
| `[REAL] 已忽略 A，请按 C 标定并等待 TELEOP_ACTIVE 后再按 A。` | 尚未 `C` 或锚点已失效 |

已使能时再按 `A` 表示撤销授权（原生窗口为切换语义；网页「启用遥操」只做启用，不是切换）。

`A` 只负责真机运动授权，不会启动 Recorder。

### 5.3 开始录制

确认机械臂、手和任务物体处于正式任务初始状态，再开始本条 episode。在 Recorder 终端输入：

```text
On
```

确认终端显示：

```text
RECORDING
candidate episode index: ...
language (frozen): ...
```

`On` 会冻结本条 episode 的语言指令。一个 episode 只执行该指令描述的一次完整任务，不要中途改变任务定义。

### 5.4 执行任务

看到 `MODE7 confirmed` 后，平缓执行任务。

执行期间：

- 保持头部和手部处于可跟踪范围（Vision Pro）或手柄、手套处于追踪状态（Quest / G7）；
- 避免突然的大幅手势或腕部跳变；
- 不要按 `C`；
- 不要移动相机、机器人底座或任务台；
- 发现跟踪丢失、异常噪声、碰撞趋势或姿态异常时，立即按 `D`，必要时使用物理急停。

手部模式可在 MuJoCo 窗口随时切换，切换保留 `C` 标定和 `A` 授权：`1`=FREE、`2`=HAND、`3`=CLAW、`4`=SCRIPT（`J` 闭合 / `K` 保持 / `L` 张开）、`5`=PINCH、`6`=TWO_FINGER。Meta + G7 流程在 `MODE7 confirmed` 后按 `6` 进入双指联动模式。

### 5.5 撤权与恢复：D → A

`D` 让手部进入无驱动力的 MODE_NULL，机械臂缓停，打印 `[REAL] DISARMED (D); active senders disabled`。`D` 永远不会重新使能。

跟踪未中断、锚点仍有效时，直接再按 `A` 即可恢复：程序重新执行第 5.2 节的 MODE7 恢复流程，双方不运动直至 `MODE7 confirmed`。发生跟踪超时后锚点被作废（`TELEOP STATE: TRACKING_TIMEOUT_DISARMED`），需按 `D → 复原场景 → C → A` 重新开始。

### 5.6 丢弃当前片段并重录：I 键

启动 `python -m sg100_teleop.data_collection.run_vla_raw_recorder`，输入 `On` 并进入 `RECORDING` 后，才会激活 **Recorder 终端**中的 `I` / `i` 热键。短按一次，无需回车，就会直接丢弃从本次 `On`（或上一次 `I` 重录）开始到现在的整个未保存片段，并自动重新开始录制，不需要再次输入 `On`。

每次 `I` 都表示重录，不再是起止标记，也没有第二次确认。删除范围包括当前暂存目录中的 RGB/深度文件、机器人采样数据和旧时间轴；已经用 `Y` 保存的 episode 不受影响，候选 episode 编号也不会增加。旧片段丢弃后不能从 Recorder 恢复。

重录复用同一个 Recorder 的 `On` 启动路径：保持相机和遥测连接、沿用本条已冻结的任务指令和采集配置，重新建立暂存目录、buffer、writer 和 sampler，帧编号与相对时间从 0 重新计起。程序会先等待按键之后的新相机帧（最多 2 秒），再开始新时间轴，避免旧画面回流或首行缺少媒体文件；不会伪造占位图。启动边界的有效性仍按原有 RAW 合同检查，不伪造有效数据。

成功时确认终端打印 `[RECORDING RESTARTED]`，新片段自动标记 `failure_recovery`（失败后恢复的数据），随后继续录制；输入 `Off` 并回车结束，按 `Y/N/Reset` 保存或丢弃。输入 `Y` 后额外询问是否为 DAgger 数据：`d/D` 标记 `dagger`，回车或 `N/n` 不添加该标签。最后只保存最近一次 `I` 之后的新片段。`READY` 和 `PENDING_CONFIRMATION` 状态下 `I` 不会触发删除或重录。请短按，不要长按，以免键盘自动重复造成连续重录。

`I` 不会控制机器人。需要人工修正场景时，先按现场安全流程用 `D` 撤销真机运动授权并确认停止，必要时使用物理急停；完成人工修正、人手工具退出相机视野且场景稳定后，再按 `I` 丢弃包含修正过程的旧片段。确认安全后才可在控制窗口按 `A` 重新授权。重录失败会报错并退出 Recorder，不能假定录制仍在继续；机器人安全停止仍由控制端负责。

操作示例：

```text
C → A → MODE7 confirmed → 确认初始状态 → On → RECORDING
正常输入操作，当前片段不准备保留
D，确认机器人停止
必要时人工复原场景，完全退出相机视野并等待稳定
I
[RECORDING RESTARTED] 已丢弃本次旧片段；candidate episode index: ...
确认安全后按 A，等待 MODE7 confirmed，重新执行本条完整任务
D → 等待稳定 → Off
Keep this episode? [Y/N/Reset]: Y
该条数据是否为 DAgger 数据？[d/D=是，Enter/N=否]: N
```

该 episode 仍可由 `Y` 保存。`I` 与结束后的确认不同：`I` 丢弃当前未保存片段并立即重录；`Y` 保存，`N` 丢弃，`Reset` 按原逻辑丢弃并清空采集缓存。

网页工作台的「丢弃当前片段并重录」要求遥操已停止、跟踪与锚点有效；跟踪或锚点失效时先 `D → 结束本条 → 丢弃本条`，再 `C → A → 开始录制`。

### 5.7 归位并准备下一条（网页工作台）

每条保存或丢弃后，点击「归位并准备下一条」可在保持设备连接的情况下把机器人送回预设初始姿态，无需关闭并重新准备设备。

流程：

1. 撤销遥操授权；
2. 向 SG100 发送手部初始目标（`thumb_j2 = -31°`，其余 `0°`）；
3. 机械臂以 25% 规划速度非阻塞移动到预设初始关节位（J1–J6 ≈ `[2.867, -105.170, 123.329, -10.844, -95.298, -73.636]°`），期间暂停 CANFD 遥操发送，连接与反馈线程保持；
4. 用新的有效关节反馈确认到位：各轴距目标 ≤ 1°、反馈速度 ≤ 0.05 rad/s、连续稳定 ≥ 0.2 秒；30 秒超时、控制器错误或反馈丢失会中止并报告失败；
5. 界面提示“机械臂已到位，手部初始指令已发送”。**手部只确认指令已发送，不代表物理到位**，请人工检查手的实际姿态；
6. 保持中立姿态，点击「确认中立并建立锚点」（或按 `C`），由新有效输入帧完成锚定；
7. 点击「启用遥操」。不会自动启用或自动开始录制。

注意：

- 归位会执行实际运动。操作前放下物体，确认预设归位路径畅通；
- 归位中不接受启用遥操、录制、切换手部模式或 `C`；「停止遥操」/ `D` 可随时中止，中止后需重新归位或重新建立锚点；
- 归位或新锚点失败不会重新使能，也不会保存、丢弃或覆盖已有 episode；
- 普通「归位」会取消尚未开始的 DAgger 姿态任务。

### 5.8 从 DAgger 初始姿态开始（网页工作台）

网页可从 JSON 文件导入一组绝对关节姿态，让机器人先移动到该姿态，再从那里开始示教。

准备设备并等待控制端就绪后，点击工位设置下方的「选取dagger初始姿态」。文件要求：

- `.json`，不超过 12 KiB；
- `schema_version: 1`、`unit: "rad"`、`angle_type: "absolute_joint_position"`；若含 `snapshot_complete` 必须为 `true`；
- `arm_joint_names` 完整包含 `joint_1`…`joint_6`，`arm_joint_angles_rad` 为对应的 6 个有限数值；
- `hand_joint_names` 完整包含 SG100 的 11 个关节名，`hand_joint_angles_rad` 为对应的 11 个有限数值。

单位必须是 rad 的绝对关节角，不会用 `hand_last_command_rad` 或 `state17_rad` 替代缺失角度。姿态会按关节名核对并排序，再检查机械臂当前软限位和手部当前关节限位；超限时报告关节名并拒绝整组姿态，不会静默裁剪后发送。参考的模拟示例文件中 `middle_j1`、`little_j1` 为正值，不满足当前真实手部限位，只能用于离线演示格式，不能直接作为该配置下的真机目标。

选取后立即执行实际运动：停止遥操 → 手部位置指令 → 机械臂 25% 规划速度非阻塞移动 → 反馈到位检查，过程与第 5.7 节相同。到位后仍需确认中立并建立锚点 → 启用遥操 → 开始录制。移动中可用「停止遥操」/ `D` 中止；录制或待确认期间不能导入其他姿态。

从该姿态开始的第一条录制会自动标记为 DAgger：待确认页自动勾选且不能取消，保存时写入 `<episode>_media/metadata.json` 的 `episode_tags: ["dagger"]`。期间按 `I` 重录会保留 DAgger 并追加 `failure_recovery` 标签。保存、丢弃后不会把 DAgger 自动标签带入下一条；再次选取文件可开始新的 DAgger 任务。

导入姿态不等于验证了反馈物理映射或训练就绪资格，手部仍经现有驱动的出站映射与 MODE7 发送。

### 5.9 正常结束

1. 任务完成后，在 MuJoCo 窗口按 `D`；
2. 确认机械臂和手已退出使能；
3. 保持最终状态 0.5～1 秒；
4. 在 Recorder 终端输入：

```text
Off
```

Recorder 会停止产生新帧、刷新写入队列并输出质量报告，然后进入：

```text
Keep this episode? [Y/N/Reset]:
```

检查通过后输入 `Y` 保存；出现任务失败、碰撞、跟踪长时间中断、图像异常、遥测异常或 writer drop/error 时输入 `N` 丢弃。`Reset` 除了丢弃 pending episode，还会清空相机/遥测环形缓存和计时状态，但保持相机连接。

网页工作台的「结束本条」依次执行：撤销运动授权 → 等待 0.75 秒 → 结束录制、刷新写入并校验；「仅停止录制」保持单独的 `Off` 语义。质量报告为 FAIL 时网页拒绝保存。

不要在 `RECORDING` 状态直接按 `Ctrl-C`；程序中断会丢弃尚未确认的 pending episode。

## 6. 按键与命令速查

| 输入 | 操作位置 | 含义 |
|---|---|---|
| `C` | MuJoCo 窗口 / 网页「建立锚点」 | 建立或重建相对锚点，不是机械回零；输入无效时被忽略；双真机模式下会先撤销真机授权 |
| `A` | MuJoCo 窗口 | 真机 ARM/DISARM 切换；启用前先执行 MODE7 零输出恢复，确认后才使能 |
| `A` | 网页「启用遥操」 | 仅启用（不是切换），需已建立锚点且跟踪有效 |
| `D` | MuJoCo 窗口 / 网页「停止遥操」 | 只撤销真机授权，不会重新使能；手部进入 MODE_NULL，机械臂缓停 |
| `E` | MuJoCo 窗口 | SG100 软件急停锁存；需要重启程序才能恢复 |
| `1`–`6` | MuJoCo 窗口 / 网页「手部模式」 | FREE / HAND / CLAW / SCRIPT / PINCH / TWO_FINGER，保留标定与授权 |
| `J` / `K` / `L` | SCRIPT 模式 | 闭合 / 保持 / 张开 |
| Quest 手柄 `B` | 右 Touch | 开始跟随机械臂（打补丁后为暂停/恢复切换） |
| Quest 手柄 `A` | 右 Touch | 暂停机械臂跟随，G7 继续控制手 |
| `On` | Recorder 终端 | 开始 episode，不控制机器人 |
| `I` / `i` | Recorder 终端 / 网页重录按钮，仅录制中 | 直接删除当前未保存片段并立即重录，无需回车；编号不增加 |
| `Off` | Recorder 终端 | 停止、flush 并验证 episode |
| `Y` | Recorder 终端 | 保存当前 pending episode |
| `N` | Recorder 终端 | 丢弃当前 episode，编号不增加 |
| `Reset` | Recorder 终端 | 丢弃并清空采集缓存，编号不增加 |
| `Ctrl-C` | 两个终端 | 退出程序；正常流程应先 `D`、`Off` 和 `Y/N` |

网页工作台在光标位于输入框、文本域或下拉框时不响应快捷键。仅手部入口 `run_hand_teleop` 使用终端命令 `C`、`A`、`D`、`E`、`Q`，每条后按回车。

`E` 是 SG100 软件急停，不能代替机械臂的物理急停。网页停止与热键也不是物理急停。

## 7. 数据目录与检查

### 7.1 正式 RAW 数据

确认保存后生成：

```text
recording/vla_raw/
  episode_000000.npz
  episode_000000_media/
    head/rgb/000000.jpg
    right_wrist/rgb/000000.jpg
```

RGB-D 模式还会在各相机目录中生成 `depth/*.png`。

RAW episode 使用 30 Hz 主时间线，但相机、机械臂、手和遥测保留各自时间戳、序号、数据年龄和有效性；不能仅凭数组非空判断数据有效。

带标签的 episode 会生成 `episode_XXXXXX_media/metadata.json`，例如 `{"episode_tags": ["failure_recovery", "dagger"]}`。`failure_recovery` 只由录制中 `I/i` 成功重录触发；`dagger` 由保存时输入 `d/D` 触发，或由网页从 DAgger 初始姿态开始的录制自动触发，两者独立、可以同时存在，不会相互推断。普通未标记数据保持原来的无 sidecar 行为。丢弃、Reset、退出和下一次 On 均不会继承上条标签。它们不是旧的 `operator_intervention`/`operator_interventions` 标注，不会制造人工介入区间或改变数据检查。历史已保存的 NPZ、媒体及其 metadata 文件不会被修改或删除。

重录后的训练合同不变：`observation.state = float32[17]`、`action = float32[17]`、head RGB、wrist RGB、task 和原有 `timestamp_ns`。`state[0:6]` 为 RM65 measured qpos，`state[6:17]` 为 SG100 measured feedback；`action[0:6]` 为 RM65 actual command，`action[6:17]` 为 SG100 effective canonical absolute command。RAW 字段仍须通过各自 validity 检查，重录不会把无效反馈变成有效训练数据。

### 7.2 控制程序诊断日志

控制程序还会生成独立会话目录：

```text
recording/YYYYMMDD_HHMMSS/
  metadata.json
  real_hardware_errors.jsonl
  mujoco_recording.npz
  arm_joint_comparison.jsonl      # 仅启用 --arm-joint-compare 时
```

仅手部入口的真机日志在 `recording/hand_<时间>/real_hardware_errors.jsonl`；网页工作台的控制端日志与 IPC 在 `recording/ui/sessions/<session-id>/`。

这些文件用于排查安全停止、跟踪异常、控制器错误以及关节偏差，不等同于正式 VLA RAW episode。真机停机事件会附带 `driver_diagnostics`（最近 64 条 SDK 错误事件、最后一次 SDK 错误及其控制台行、最近反馈与最后发送的 SDK 目标）。

### 7.3 保存后检查

将编号替换为刚保存的 episode：

```bash
python -m sg100_teleop.data_collection.inspect_vla_episode \
  recording/vla_raw/episode_000000.npz
```

至少检查：

- episode 时长和 30 Hz tick 数合理；
- `head`、`right_wrist` RGB 文件数与数据帧索引一致；
- required camera valid 比例正常；
- telemetry、arm command/feedback、hand command/feedback 的 age 和 valid 状态；
- 无 writer error、queue drop、媒体缺失或 sequence 异常；
- 语言指令与实际任务一致；
- desired、effective、measured 字段没有被混淆。

当前 SG100 的精确 canonical 反馈映射 `F_fb` 尚未完成独立验证，Recorder 会诚实保留 `training_ready=False` / `RAW_CAPTURE_QUARANTINED`。这表示数据仍是待校准的 RAW 证据，不能直接宣称为可训练的真实状态—动作数据；不代表相机或 Recorder 损坏。

在 `training_ready`、`hardware_execution` 和 SG100 `F_fb` 条件未满足前，不要强行生成或发布为正式训练数据。

## 8. 常见问题

### 8.1 输入 On 被拒绝

检查：

- D455/D405 是否都显示 READY；
- `--required-cameras` 与实际连接设备一致；
- 控制端是否包含 `--telemetry-publish 127.0.0.1:5560`；
- 两个进程的 UDP 地址和端口是否完全一致；
- 控制程序是否仍在运行并持续发布遥测。

### 8.2 按 A 后手立即停止

查看最新 `real_hardware_errors.jsonl`。常见原因包括：

- `TRACKING_SPIKE`：目标变化超过 1 rad；
- `PER_CYCLE_DELTA_EXCEEDED`：使能后的后续相邻目标帧变化超过 0.20 rad；
- `STALE_AVP_TRACKING`：跟踪数据过期；
- `TRANSPORT_STALL` / `TRANSPORT_FEEDBACK_MISSING`：SG100 反馈停止；
- `UNEXPECTED_RX_MODE`：返回的手部关节模式异常；
- `CRC_STORM`：串口 CRC 错误集中出现；
- `SG100_FAULT`：本次连接中 SDK 曾触发错误回调，`C/A` 不清除，需重启。

恢复前先按 `D`，重新确认跟踪和现场安全，再按 `C` 建立新锚点，最后按 `A`。不要通过增大或删除安全阈值来掩盖跟踪或通信故障。

### 8.3 A 后提示 resume failed

`[REAL] resume failed: ...` 表示 MODE7 恢复未在 0.5 秒内确认或期间状态变化，双方保持停止：

| 提示 | 处理 |
|---|---|
| `手部 MODE7 恢复超时，双方保持停止；请检查手部反馈` | 检查 SG100 串口、供电与反馈；查看 `driver_diagnostics` |
| `AVP 跟踪或锚点失效；请结束并丢弃本条后重新建立锚点` | 录制中先 `Off → N`，恢复跟踪后 `C → A` |
| `手部故障或串口断开，双方保持停止` | 排除 SG100 故障后重启控制端 |
| `臂手状态不一致，已停止双方：...` | 一侧安全保护触发，另一侧随之停止，查看 `hand_stop_reason` |

另有两类错误在按下 `A` 的瞬间抛出，原生窗口显示为 `[REAL] A 启用失败：...`，程序随即撤销双方授权：

| 提示 | 处理 |
|---|---|
| `手部需要有效 C 锚点且没有急停锁存` | 先 `C`；若按过 `E` 需重启 |
| `手部没有可恢复的有效锚点` | 尚无已接受的 SDK 目标，先 `C` |

### 8.4 机械臂突然停止

查看控制终端和 `real_hardware_errors.jsonl`，重点检查：

- `target_stale`；
- `feedback_stale`；
- controller error，例如 `4109`；
- gross follow error；
- 网络断开或发送失败。

出现控制器错误后先按 `D`，按控制器说明解除故障；不要连续按 `A` 尝试强行恢复。

### 8.5 Vision Pro 跟踪帧被拒绝

常见日志包括：

```text
Cannot normalize near-zero vector
target_pose rotation must have determinant +1
target_pose rotation must be orthonormal
```

这通常表示手部骨架暂时无效或姿态矩阵异常。把手重新放回可见区域并保持稳定。如果正在录制，先执行 `D → Off → N` 丢弃异常 episode；恢复有效跟踪后，从 `C → 稳定 → A → 确认初始状态 → On` 重新开始。

### 8.6 MuJoCo 手不动但真机手在动

这可能是 MuJoCo 真机手部显示没有使用有效 canonical 反馈刷新，不应据此判断真机命令没有发送。以控制终端的 `SG100 command debug`（`--sg100-command-debug`）、`real_hardware_errors.jsonl` 和正式遥测字段为准，并先撤销真机授权再排查。

### 8.7 停在 WAITING_FOR_TRACKING（Meta / G7）

查看终端 `[TRACKING]` 行，格式为 `Meta=<状态> | G7=<状态>`：

| 状态 | 含义与处理 |
|---|---|
| `Meta=position_source_is_not_right_touch` | Unity 未选中右 Touch。戴上头显，唤醒实体右手柄，确认 Quest Link 已从裸手切回控制器 |
| `Meta=right_touch_not_tracked` | 将右手柄置于头显可追踪范围内，避免遮挡 |
| `Meta=right_touch_position_or_rotation_invalid` | 右 Touch 位姿不完整，检查头显追踪 |
| `Meta=position_rotation_device_mismatch` | 在 Unity 中把位置和旋转绑定到同一个右 Touch |
| `Meta=TCP_DISCONNECTED` 或连接被拒绝 | 确认 Unity `Main` 场景在 Play、Console 显示等待连接，再重启 Python 程序 |
| `Meta=PAUSED`、`G7=OK` | 两路位姿有效，可按 `C` 标定；手柄暂停只影响机械臂跟随 |
| `G7=G7_STATUS_2` | 手套在线但 SDK 未跟踪到手指。检查指套和手背磁源位置，抬手离开桌面，活动五指 |
| `G7=G7_STATUS_3` | 手套位姿解算不稳定 |
| `G7=G7_OFFLINE` | 检查手套连接 |
| `G7=G7_STALE` / `G7_DISCONTINUITY` / `G7_CONNECTION_CHANGED` | 帧过期、输入断点或手套重新连接；恢复后需重新 `C/A` |
| `NO_FRAME` / `STALE` | 尚未收到数据或数据已超时 |

其他 G7 启动错误：`The configured SG100 right hand requires a right G7 glove` 表示接了左手套；`G7 ctypes ABI mismatch` / `G7 SDK ABI 4 is required` 表示 SDK 版本不匹配，程序拒绝加载。

先退出占用 G7 串口或 Unity 的其他程序，再用第 4.3 节的双仿真命令排查。

### 8.8 归位或 DAgger 姿态导入失败（网页）

| 提示 | 原因 |
|---|---|
| `归位等待到位超时` | 30 秒内反馈未确认到位，检查是否有阻挡或规划未执行 |
| `归位时机械臂反馈过期、无效或控制器报错` | 反馈超过 250 ms、控制器错误码非 0 |
| `归位时手部反馈过期、无效或没有进入 MODE7` | 手部反馈超过 100 ms 或未进入 MODE7 |
| `机械臂初始姿态超出当前关节软限位` | 导入的臂关节角越界，拒绝整组姿态 |
| `手部初始姿态超出当前关节限位：...` | 导入的手关节角越界，提示中列出关节名 |
| `归位要求双真机已连接且没有急停锁存` | 需双真机且未按过 `E` |
| `请先保存或丢弃当前数据，再归位` | 当前处于录制或待确认状态 |

### 8.9 相机掉帧或写入失败

检查 USB 带宽、磁盘空间、writer queue drop 和相机 age。正式 RGB 基线优先使用 `--camera-modalities rgb`；不要通过复制上一帧或生成黑图来填补缺失数据。异常 episode 应丢弃后重新采集。

## 9. 一轮多条数据的建议流程

1. 先完成一次不保存的短流程，验证机器人、相机和遥测；
2. 固定任务指令、相机位置、机器人初始姿态和物体初始位置；
3. 完成 `C/A` 准备并确认 `MODE7 confirmed` 和任务初始状态后，再为每条 episode 输入 `On`，只执行一次完整任务；
4. 每条结束后检查报告，再决定 `Y` 或 `N`；
5. 下一条开始前恢复相同初始状态（网页可点「归位并准备下一条」）；
6. 不要在同一批数据中临时改变滤波、安全参数、相机模态或坐标映射；
7. 批次结束时先 `D`，再退出 Recorder 和控制程序；
8. 备份整个 `recording/vla_raw` 目录以及相应的控制诊断会话目录。

## 10. 现场检查清单

开始本轮前：

- [ ] 已激活对应 Conda 环境；
- [ ] 输入设备已就绪：AVP / Quest + Unity Play / 右手 G7；
- [ ] 第 3 节标定文件齐全：`avp_right_calibration.yaml`；Meta 输入有 `vr_position_calibration.json` 且矩阵与当前工位朝向一致；G7 已完成个人手型 BIN 并通过 `--glove-profile` 指定；
- [ ] RM65、SG100、D455、D405 均已连接；
- [ ] 相机序列号和 SG100 串口正确，G7 与 SG100 串口不同；
- [ ] RM65 与输入设备网络可达；
- [ ] 物理急停有效且可触达；
- [ ] `arm-tool-profile=sg100_attached`；
- [ ] 启动回初始位路径畅通（`--origin_position true` 或网页勾选时）；
- [ ] Recorder 显示两台相机 READY；
- [ ] 控制端遥测地址为 `127.0.0.1:5560`；
- [ ] 任务指令和初始场景已经确认。

每条 episode：

- [ ] `C` 后跟踪稳定，终端显示 `TELEOP_ACTIVE`；
- [ ] 确认安全后按 `A`，等待 `MODE7 confirmed`，控制链与任务初始状态均已准备好；
- [ ] Recorder 输入 `On`；
- [ ] 完整执行一次任务；
- [ ] 如需放弃当前片段，必要时先按 `D` 确认停止并复原场景，退出并稳定后在 Recorder 短按 `I`，确认 `RECORDING RESTARTED`，再按安全流程执行新任务；
- [ ] 按 `D` 撤销授权；
- [ ] 保留最终稳定状态；
- [ ] Recorder 输入 `Off`；
- [ ] 检查报告后选择 `Y` 或 `N`；
- [ ] 保存后运行 inspector；
- [ ] 恢复下一条数据的初始状态。


## 11. 任务初始参考图
```bash
python -m sg100_teleop.camera.view_head_camera_reference
```
查看参考图
```bash
cd /home/c/AVP-SG100

/home/c/miniconda3/envs/avp_sg100/bin/python -m \
  sg100_teleop.camera.view_head_camera_reference \
  --reference-image recording/head_camera_reference/head_20261021_105921_505646_inverted.png\
  --alpha 0.5
  ```
