# AVP-SG100 真机数采操作文档

网页操作入口与启动方式见 [本机数采工作台](web_ui/README.md)。以下保留原生双终端操作方式。

本文面向使用 Apple Vision Pro 遥操作 RM65-B 机械臂与 SG100 灵巧手的现场数采人员。正式数采采用两个独立进程：

- 控制端：接收 AVP 跟踪，计算机械臂 IK 和手部重定向，驱动真机，并发布只读遥测；
- 数采端：采集 D455 头部相机、D405 腕部相机和机器人遥测，按 30 Hz 写入 RAW episode。

数采端不会连接或控制机器人。`On` 只开始录制，真正的真机运动授权仍由 MuJoCo 窗口中的 `A` 键控制。

## 1. 标准操作顺序

正式 Stage-1 episode 推荐在控制链和任务初始状态准备完成后再开始录制：

```text
设备与遥测 READY → C → 等待稳定 → A → 确认任务初始状态 → On → 执行任务 → D → 等待稳定 → Off → Y/N/Reset
```

各步骤含义：

1. `C`：在 MuJoCo 窗口建立 AVP 相对锚点；
2. 等待稳定：保持手腕和手势不动 1～2 秒；
3. `A`：再次确认现场安全后，在 MuJoCo 窗口授权真机运动；
4. 确认任务初始状态：控制链、机器人和任务物体均已准备好；
5. `On`：在 Recorder 终端开始本条 episode；
6. 执行任务：完成一次完整操作；若需放弃当前片段，先停止遥操、复原场景，再用 `I` 丢弃并重录；
7. `D`：撤销真机运动授权；
8. 等待稳定：保留任务结束后的静止状态 0.5～1 秒；
9. `Off`：在 Recorder 终端停止并验证本条数据；
10. `Y/N/Reset`：根据报告保存、丢弃或丢弃并清空采集缓存。输入 `Y` 后再确认是否为 DAgger 数据：`d/D` 表示是，回车或 `N/n` 表示否，随后保存。

正式录制期间不要再次按 `C`，避免把坐标重建过程写入任务轨迹。
若曾在 `C/A` 等准备操作前就输入 `On`，D2 会基于 action / telemetry validity 正确裁除缺少完整 17D action 证据的 preparation 数据。调整顺序是为了减少无效 RAW pre-roll，让 episode 边界更贴近真实任务边界。

## 2. 设备与网络

### 2.1 设备清单

- Apple Vision Pro，运行 Tracking Streamer；
- RM65-B 机械臂，当前控制器地址 `192.168.1.18:8080`；
- SG100 灵巧手，当前串口 `/dev/ttyUSB0`，波特率 1,000,000；
- Intel RealSense D455 头部相机；
- Intel RealSense D405 腕部相机；
- 可随时触达的物理急停；
- 足够的磁盘空间。

### 2.2 启动前检查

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
- AVP 电量、相机连接和磁盘空间足够完成本轮采集。

## 3. 启动正式数采

使用两个终端。建议先启动 Recorder，使相机和 UDP 接收端先进入等待状态，再启动控制程序。

### 3.1 终端 1：Recorder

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
WRIST D405: READY
Robot telemetry: WAITING
STATE: READY
READY (输入 On):
```

默认情况下 D455 和 D405 都只使用 RGB。若研发任务需要保留深度，显式增加：

```bash
--camera-modalities rgb,depth
```

深度数据是对齐到彩色图的原始 Z16 `uint16` PNG，会明显增加 USB、CPU、磁盘和写入压力。

### 3.2 终端 2：AVP 真机控制与遥测

```bash

conda activate avp_sg100

python -m sg100_teleop.sim.run_avp_arm_hand_sim     --calibration sg100_teleop/config/avp_right_calibration.yaml   --usdz sg100_teleop/assets/rm65_sg100/usdz/rm65_sg100_realworld_teleop_compat.usdz --wrist-roll-ik   --arm-backend real   --arm-ip 192.168.1.18   --arm-safety-profile 10   --arm-tool-profile sg100_attached   --hand-backend real   --hand-port /dev/ttyUSB0 --origin_position true --telemetry-publish 127.0.0.1:5560   --telemetry-publish-hz 100   --verbose  --ip 192.168.2.106
```

说明：

- `--origin_position` 默认 `true`，不改变原有流程：双真机连接成功后会先设置机械手初始姿态，再让机械臂回到配置的初始关节位置；启动前务必确认路径和工作区安全；
- 如不希望机械臂、机械手回初始位置，将参数改成 `--origin_position false`（也接受 `--origin-position false`）。这会同时跳过两者的启动位置指令，连接、反馈读取和后续 `C/A` 授权不变；它不是断电或主动锁定当前位置；
- 后续遥操作仍需先按 `C` 建立锚点，再按 `A` 授权；
- `--telemetry-publish` 是正式 VLA 数采必需参数；
- `--arm-joint-compare` 只增加 2 Hz 只读诊断日志，可用于核对 MuJoCo、反馈和实际下发角度；
- `arm_not_moving` 自动停止默认关闭，但反馈超时、目标超时、控制器故障和大跟随误差保护仍然有效；
- 当前手部首条有效命令不执行单周期变化检查，但仍受 1 rad 跟踪突变保护和 4 rad/s 速度限制；
- 不要在正式数采时临时改变 `attach`、关节映射、滤波、follow 模式或安全参数。

## 4. 单条 Episode 操作

### 4.1 建立锚点

1. 戴上 Vision Pro 并进入场景；
2. 确认手部骨架和手腕跟踪连续；
3. 将机械臂、灵巧手和任务物体置于预定初始状态；
4. 手腕和手势保持稳定，在 MuJoCo 窗口按 `C`；
5. 等待终端出现锚点建立成功信息；
6. 继续保持稳定 1～2 秒。

`C` 只是相对遥操作锚点，不是机械零位，也不会让真机回零。

### 4.2 授权并开始录制

人工再次确认工作区安全后，在 MuJoCo 窗口按 `A`。确认机械臂、手和任务物体处于正式任务初始状态，再开始本条 episode。`A` 只负责真机运动授权，不会启动 Recorder。

在 Recorder 终端输入：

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

### 4.3 执行任务

看到机械臂和手均进入 enabled 状态后，平缓执行任务。

执行期间：

- 保持头部和手部处于 Vision Pro 可跟踪范围；
- 避免突然的大幅手势或腕部跳变；
- 不要按 `C`；
- 不要移动相机、机器人底座或任务台；
- 发现跟踪丢失、异常噪声、碰撞趋势或姿态异常时，立即按 `D`，必要时使用物理急停。

### 4.4 丢弃当前片段并重录：I 键

启动 `python -m sg100_teleop.data_collection.run_vla_raw_recorder`，输入 `On` 并进入 `RECORDING` 后，才会激活 **Recorder 终端**中的 `I` / `i` 热键。短按一次，无需回车，就会直接丢弃从本次 `On`（或上一次 `I` 重录）开始到现在的整个未保存片段，并自动重新开始录制，不需要再次输入 `On`。

每次 `I` 都表示重录，不再是起止标记，也没有第二次确认。删除范围包括当前暂存目录中的 RGB/深度文件、机器人采样数据和旧时间轴；已经用 `Y` 保存的 episode 不受影响，候选 episode 编号也不会增加。旧片段丢弃后不能从 Recorder 恢复。

重录复用同一个 Recorder 的 `On` 启动路径：保持相机和遥测连接、沿用本条已冻结的任务指令和采集配置，重新建立暂存目录、buffer、writer 和 sampler，帧编号与相对时间从 0 重新计起。程序会先等待按键之后的新相机帧（最多 2 秒），再开始新时间轴，避免旧画面回流或首行缺少媒体文件；不会伪造占位图。启动边界的有效性仍按原有 RAW 合同检查，不伪造有效数据。

成功时确认终端打印 `[RECORDING RESTARTED]`，新片段自动标记 `failure_recovery`（失败后恢复的数据），随后继续录制；输入 `Off` 并回车结束，按 `Y/N/Reset` 保存或丢弃。输入 `Y` 后额外询问是否为 DAgger 数据：`d/D` 标记 `dagger`，回车或 `N/n` 不添加该标签。最后只保存最近一次 `I` 之后的新片段。`READY` 和 `PENDING_CONFIRMATION` 状态下 `I` 不会触发删除或重录。请短按，不要长按，以免键盘自动重复造成连续重录。

`I` 不会控制机器人。需要人工修正场景时，先按现场安全流程用 `D` 撤销真机运动授权并确认停止，必要时使用物理急停；完成人工修正、人手工具退出相机视野且场景稳定后，再按 `I` 丢弃包含修正过程的旧片段。确认安全后才可在控制窗口按 `A` 重新授权。重录失败会报错并退出 Recorder，不能假定录制仍在继续；机器人安全停止仍由控制端负责。

操作示例：

```text
C → A → 确认初始状态 → On → RECORDING
正常 AVP 操作，当前片段不准备保留
D，确认机器人停止
必要时人工复原场景，完全退出相机视野并等待稳定
I
[RECORDING RESTARTED] 已丢弃本次旧片段；candidate episode index: ...
确认安全后按 A，重新执行本条完整任务
D → 等待稳定 → Off
Keep this episode? [Y/N/Reset]: Y
该条数据是否为 DAgger 数据？[d/D=是，Enter/N=否]: N
```

该 episode 仍可由 `Y` 保存。`I` 与结束后的确认不同：`I` 丢弃当前未保存片段并立即重录；`Y` 保存，`N` 丢弃，`Reset` 按原逻辑丢弃并清空采集缓存。

### 4.5 正常结束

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

不要在 `RECORDING` 状态直接按 `Ctrl-C`；程序中断会丢弃尚未确认的 pending episode。

## 5. 按键与命令速查

| 输入 | 操作位置 | 含义 |
|---|---|---|
| `C` | MuJoCo 窗口 | 建立或重建 AVP 相对锚点，不是机械回零 |
| `A` | MuJoCo 窗口 | 真机 ARM/DISARM 切换 |
| `D` | MuJoCo 窗口 | 只撤销真机授权，不会重新使能 |
| `E` | MuJoCo 窗口 | SG100 软件急停锁存；需要重启程序才能恢复 |
| `On` | Recorder 终端 | 开始 episode，不控制机器人 |
| `I` / `i` | Recorder 终端，仅 On 后录制中 | 直接删除当前未保存片段并立即重录，无需回车；编号不增加 |
| `Off` | Recorder 终端 | 停止、flush 并验证 episode |
| `Y` | Recorder 终端 | 保存当前 pending episode |
| `N` | Recorder 终端 | 丢弃当前 episode，编号不增加 |
| `Reset` | Recorder 终端 | 丢弃并清空采集缓存，编号不增加 |
| `Ctrl-C` | 两个终端 | 退出程序；正常流程应先 `D`、`Off` 和 `Y/N` |

`E` 是 SG100 软件急停，不能代替机械臂的物理急停。

## 6. 数据目录与检查

### 6.1 正式 RAW 数据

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

带标签的 episode 会生成 `episode_XXXXXX_media/metadata.json`，例如 `{"episode_tags": ["failure_recovery", "dagger"]}`。`failure_recovery` 只由录制中 `I/i` 成功重录触发；`dagger` 只由保存时输入 `d/D` 触发，两者独立、可以同时存在，不会相互推断。普通未标记数据保持原来的无 sidecar 行为。丢弃、Reset、退出和下一次 On 均不会继承上条标签。它们不是旧的 `operator_intervention`/`operator_interventions` 标注，不会制造人工介入区间或改变数据检查。历史已保存的 NPZ、媒体及其 metadata 文件不会被修改或删除。

重录后的训练合同不变：`observation.state = float32[17]`、`action = float32[17]`、head RGB、wrist RGB、task 和原有 `timestamp_ns`。`state[0:6]` 为 RM65 measured qpos，`state[6:17]` 为 SG100 measured feedback；`action[0:6]` 为 RM65 actual command，`action[6:17]` 为 SG100 effective canonical absolute command。RAW 字段仍须通过各自 validity 检查，重录不会把无效反馈变成有效训练数据。

### 6.2 控制程序诊断日志

控制程序还会生成独立会话目录：

```text
recording/YYYYMMDD_HHMMSS/
  metadata.json
  real_hardware_errors.jsonl
  mujoco_recording.npz
  arm_joint_comparison.jsonl
```

这些文件用于排查安全停止、跟踪异常、控制器错误以及关节偏差，不等同于正式 VLA RAW episode。

### 6.3 保存后检查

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

## 7. 常见问题

### 7.1 输入 On 被拒绝

检查：

- D455/D405 是否都显示 READY；
- `--required-cameras` 与实际连接设备一致；
- 控制端是否包含 `--telemetry-publish 127.0.0.1:5560`；
- 两个进程的 UDP 地址和端口是否完全一致；
- 控制程序是否仍在运行并持续发布遥测。

### 7.2 按 A 后手立即停止

查看最新 `real_hardware_errors.jsonl`。常见原因包括：

- `TRACKING_SPIKE`：目标变化超过 1 rad；
- `PER_CYCLE_DELTA_EXCEEDED`：使能后的后续相邻目标帧变化超过 0.20 rad；
- `STALE_AVP_TRACKING`：AVP 跟踪数据过期；
- `TRANSPORT_STALL` / `TRANSPORT_FEEDBACK_MISSING`：SG100 反馈停止；
- `UNEXPECTED_RX_MODE`：返回的手部关节模式异常；
- `CRC_STORM`：串口 CRC 错误集中出现。

恢复前先按 `D`，重新确认跟踪和现场安全，再按 `C` 建立新锚点，最后按 `A`。不要通过增大或删除安全阈值来掩盖跟踪或通信故障。

### 7.3 机械臂突然停止

查看控制终端和 `real_hardware_errors.jsonl`，重点检查：

- `target_stale`；
- `feedback_stale`；
- controller error，例如 `4109`；
- gross follow error；
- 网络断开或发送失败。

出现控制器错误后先按 `D`，按控制器说明解除故障；不要连续按 `A` 尝试强行恢复。

### 7.4 Vision Pro 跟踪帧被拒绝

常见日志包括：

```text
Cannot normalize near-zero vector
target_pose rotation must have determinant +1
target_pose rotation must be orthonormal
```

这通常表示手部骨架暂时无效或姿态矩阵异常。把手重新放回可见区域并保持稳定。如果正在录制，先执行 `D → Off → N` 丢弃异常 episode；恢复有效跟踪后，从 `C → 稳定 → A → 确认初始状态 → On` 重新开始。

### 7.5 MuJoCo 手不动但真机手在动

这可能是 MuJoCo 真机手部显示没有使用有效 canonical 反馈刷新，不应据此判断真机命令没有发送。以控制终端的 `SG100 command debug`、`real_hardware_errors.jsonl` 和正式遥测字段为准，并先撤销真机授权再排查。

### 7.6 相机掉帧或写入失败

检查 USB 带宽、磁盘空间、writer queue drop 和相机 age。正式 RGB 基线优先使用 `--camera-modalities rgb`；不要通过复制上一帧或生成黑图来填补缺失数据。异常 episode 应丢弃后重新采集。

## 8. 一轮多条数据的建议流程

1. 先完成一次不保存的短流程，验证机器人、相机和遥测；
2. 固定任务指令、相机位置、机器人初始姿态和物体初始位置；
3. 完成 `C/A` 准备并确认任务初始状态后，再为每条 episode 输入 `On`，只执行一次完整任务；
4. 每条结束后检查报告，再决定 `Y` 或 `N`；
5. 下一条开始前恢复相同初始状态；
6. 不要在同一批数据中临时改变滤波、安全参数、相机模态或坐标映射；
7. 批次结束时先 `D`，再退出 Recorder 和控制程序；
8. 备份整个 `recording/vla_raw` 目录以及相应的控制诊断会话目录。

## 9. 现场检查清单

开始本轮前：

- [ ] 已激活 `avp_sg100` 环境；
- [ ] AVP、RM65、SG100、D455、D405 均已连接；
- [ ] 相机序列号和 SG100 串口正确；
- [ ] RM65 与 AVP 网络可达；
- [ ] 物理急停有效且可触达；
- [ ] `arm-tool-profile=sg100_attached`；
- [ ] Recorder 显示两台相机 READY；
- [ ] 控制端遥测地址为 `127.0.0.1:5560`；
- [ ] 任务指令和初始场景已经确认。

每条 episode：

- [ ] `C` 后跟踪稳定；
- [ ] 确认安全后按 `A`，控制链与任务初始状态均已准备好；
- [ ] Recorder 输入 `On`；
- [ ] 完整执行一次任务；
- [ ] 如需放弃当前片段，必要时先按 `D` 确认停止并复原场景，退出并稳定后在 Recorder 短按 `I`，确认 `RECORDING RESTARTED`，再按安全流程执行新任务；
- [ ] 按 `D` 撤销授权；
- [ ] 保留最终稳定状态；
- [ ] Recorder 输入 `Off`；
- [ ] 检查报告后选择 `Y` 或 `N`；
- [ ] 保存后运行 inspector；
- [ ] 恢复下一条数据的初始状态。


## 10. 任务初始参考图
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

## G7 手套接管工作对本流程的影响（2026-12-16/17）

本流程（普通 AVP 数采）的步骤、按键、RAW v4 字段和 curator 行为没有变化：同一组固定输入在基线与本树上
得到相同的手部目标、抓取模式命令和 schema 常量，`sg100_teleop/tests` 全套的通过/失败/跳过逐项相同。
G7 手套接管手部的录制（`hand_only_v1`）走另一条分支，由 data-engineering 在批次声明为真机 DAgger 数据后
调用，说明见 `data_collection/VLA_RAW_DATA_COLLECTION.md` 末尾一节和 `README.md` 的 G7 一节。
共用代码上的变化：工位释放可带上设备自己的停机/释放报告；RM65 发送线程已停时拒绝使能、发送循环出错先停臂；
相机帧多一个 `device_clock` 字段。以上均为本地检查，没有连接设备。
