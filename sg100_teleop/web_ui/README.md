# AVP-SG100 本机数采工作台

实现基准：远端 `Biyi`，提交 `f7fcc5c171a8218460d1af5a3d62938201fb521d`。
保留原生 MuJoCo 诊断窗口、原有控制参数、手部模式与 30 Hz RAW 数采合同。

## 启动

使用原有 AVP 数采 Python 环境，在项目根目录运行：

```bash
python -m sg100_teleop.web_ui
```

浏览器打开 `http://127.0.0.1:8090`。更换端口可加 `--port 8091`。
打开页面不会连接机器人；点击“准备设备”才会启动相机和控制进程。
首次填写实际 D455、D405 序列号、AVP/RM65 地址和手部串口。
若 SDK 不在原有默认位置，可填写 SDK 目录。

本开发副本可以使用原项目现有虚拟环境：

```bash
cd /data/projects/VisionProTeleop/worktrees/biyi-web-ui
/data/projects/VisionProTeleop/.venv/bin/python -m sg100_teleop.web_ui
```

仅查看交互、验证录制保存流程时使用离线演示：

```bash
/data/projects/VisionProTeleop/.venv/bin/python -m sg100_teleop.web_ui --demo
```

演示使用合成 RGB 与模拟遥测，不连接真实硬件。默认数据写入
`recording/ui-demo/vla_raw`，NPZ 标记 `capture_source=offline_demo`，
`dataset_status=OFFLINE_DEMO_NOT_TRAINING`。禁止使用默认正式 RAW 目录保存演示数据。

## 日常流程

### 从 JSON 选取 DAgger 初始姿态

准备设备并等待控制端就绪后，点击其下方的“选取dagger初始姿态”。文件选择器
仅接受 `.json`，上传后后端按 `emergency_stop_simulated.json` 的 schema v1 读取
`arm_joint_angles_rad`（6 维）和 `hand_joint_angles_rad`（11 维），使用 `*_joint_names`
核对并排列关节顺序。单位必须为 `rad`，`angle_type` 必须为
`absolute_joint_position`，不使用 `hand_last_command_rad` 或 `state17_rad` 替代缺失角度。

选取后立即按现有归位流程移动：停止遥操、手部位置指令、机械臂 25% 规划速度的
非阻塞移动、反馈到位检查。到位后仍需确认中立并建立锚点 → 启用遥操 → 开始录制。
后续 C/A、手部重定向、30 Hz RAW 采集和回放确认流程沿用原有逻辑。
移动中可以使用停止遥操 / D 中止；录制或待确认期间不能导入其他姿态。

从该姿态开始的第一条录制会自动标为 DAgger，待确认页自动勾选且不能取消。
保存时仍写入原有 `<episode>_media/metadata.json` 的 `episode_tags: ["dagger"]`，
需要人工确认保存；期间按 I 重录时保留 DAgger，并追加原有 `failure_recovery` 标签。
保存、丢弃后不会将 DAgger 自动标签带入下一条；再次选取文件可开始新的 DAgger 任务。
普通“归位并准备下一条”会取消尚未开始的 DAgger 姿态任务。

JSON 最大 12 KiB；格式、维数、关节名称、有限数值和真机当前关节限位都会检查。
超限文件会报告关节名称，拒绝整组姿态，不会静默裁剪后发送。
参考文件标为模拟示例，其中正值 `middle_j1`、`little_j1` 不满足当前真实手部限位，
可用于离线演示格式，不能直接作为该配置下的真机目标。手部仍通过现有驱动的
出站映射与 MODE7 发送，不将导入视作对反馈物理映射或训练就绪资格的验证。

## 常规采集步骤

1. 填写工位设置和任务，点击“准备设备”。工位配置会自动保存。
2. 如果勾选“启动时执行回初始位”，本步骤会执行原有 Biyi 启动运动：
   手部初始姿态和机械臂配置初始姿态。启动前确认工作区；该运动早于 C/A。
3. 确认两个 RGB 画面与遥测正常，点击“建立锚点”，等待完成。
4. 点击“启用遥操”，确认初始场景，再点击“开始录制”。
5. 完成任务后点击“结束本条”：撤销运动授权，等待 0.75 秒，结束录制、刷新写入并校验。
6. 使用同步帧滑块或播放按钮检查两路录像；选择是否标记 DAgger，保存或丢弃。
7. 下一条任务前点击“归位并准备下一条”，按提示确认中立姿态并建立新锚点。
8. 完成本轮后点击“关闭本轮设备”。正在录制或等待确认时，需要先处理当前片段。

“仅停止录制”位于单独操作区，保持原有 Off 语义，不代替停止遥操。
“停止遥操”按钮和 D 快捷键在结束操作、刷新写入时仍可使用。
停止未获得控制端确认时，网页会明确报告，不能据此认定机器人已停稳。

### 保持连接：归位并准备下一条

每条保存或丢弃后，点击“归位并准备下一条”，无需关闭/重新准备设备。
流程为：当前数据已处理 → 撤销遥操授权 → 手部初始指令、机械臂预设归位 →
机械臂反馈确认到位 → 提示中立姿态 → 点击“确认中立并建立锚点”（或 C） →
新有效 AVP 帧完成锚点重建 → 等待点击“启用遥操”。不会自动启用或自动开始录制。

归位按钮会执行实际运动。操作前放下物体，并确认预设归位路径畅通。
沿用 Biyi 初始关节姿态、手部初始目标和 25% 规划速度；机械臂运行中使用
`rm_movej(..., block=0)`，保留连接和反馈线程，暂停 CANFD 发送。
到位要求新的有效关节反馈：各轴距离目标不超过 1°、反馈速度不超过 0.05 rad/s，
连续稳定至少 0.2 秒；30 秒超时、控制器错误、反馈丢失会停止归位并报告失败。
手部同时检查串口、故障与 MODE7 回调新鲜度。

由于现有手部 F_fb 仍未完成独立验证，界面明确区分“机械臂反馈已到位”与
“手部初始指令已发送”；确认中立时也请检查手部实际初始姿态，不把发送成功当作
手部物理到位证明。手部映射和训练就绪语义保持不变。

归位中不接受启用遥操、录制、切换手部模式或 C 标定。“停止遥操”/D 可中止
归位，原生 E 会继续执行手部急停锁存。中止后需重新建立锚点才可启用。
归位或新锚点失败不会重新使能，也不会保存、丢弃或覆盖已有 episode。
双相机、录制器、遥测、设备句柄和原生窗口保持原会话。

### 手部模式与快捷键

| 输入 | 功能 |
|---|---|
| 1 / FREE | 自由模式 |
| 2 / HAND | 手形模式 |
| 3 / CLAW | 夹爪模式 |
| 4 / SCRIPT | 脚本控制 |
| 5 / PINCH | 捏取模式 |
| 6 / TWO_FINGER | Biyi 原有联动模式 |
| J / K / L | SCRIPT 模式闭合 / 保持 / 张开 |
| C | 建立锚点 |
| A | 网页为明确“启用”；原生窗口保留原有 ARM/DISARM 切换 |
| D | 停止遥操 |
| I | 丢弃未保存片段并立即重录 |

两处的数字键和页面模式按钮进入同一控制线程，网页根据控制端状态更新选中模式。
输入任务指令、IP、序列号等文本时，网页不响应上述快捷键。
录制中与待确认期间锁定 C，避免坐标重建被混入同一条数据。

### D / I 后恢复遥操

D 会让手部进入无驱动力的 MODE_NULL。A 现在先用最后已接受的 SDK 目标发送
零输出 MODE7 恢复帧，等待该请求之后的新有效 MODE7 回调，再启用机械臂与手。
等待期间页面显示“正在恢复手部 MODE7”，双方不运动；0.5 秒内无法确认、反馈
异常或故障时双方保持停止。D 可取消待确认使能，迟到的回调不会重新启用。
单侧执行过程中安全停止，也会停止另一侧，避免只剩机械臂继续运动。

正常重录仍为 D → 复原场景 → I → A，等待双方启用后继续示教。
I 会自动开始新片段，因此录制期间 C 仍保持锁定。若跟踪失效或确实需要重建
锚点，先 D → 结束本条 → 丢弃本条，再 C → A → 开始录制；不会在录制中
重建坐标来绕过数据边界。错误面板保留手部停止原因，原有跳变/速度/反馈保护不变。

### 失败恢复重录

先停止遥操，确认机器人停止，人工复原场景并退出相机画面，再按网页 I 或点击重录。
只删除当前未保存片段；连接、指令、候选编号保持。新片段自动标记 `failure_recovery`。
重新启用遥操后继续任务。DAgger 标签独立选择，沿用原有媒体目录 metadata 合同。

## RGB 与质量显示

两路预览复用 Recorder 相机，不再次打开 USB 相机。
独立线程最多按 12 fps 编码预览 JPEG，并仅保留每路最新帧；正式采集维持 30 Hz，
原有录制 JPEG 质量与 RAW 时间戳不受预览影响。界面标出采集帧率与当前帧年龄。

“设为初始参考”保存当前头部画面。勾选叠加并调整透明度，辅助恢复场景；
叠加仅在网页显示，训练图像仍为原始相机 RGB。

相机 READY 必须有新鲜画面。即使曾收到过帧，过期后也不能开始新录制。
整个 episode 都没有有效 RGB 帧时，质量报告为 FAIL；网页拒绝将 FAIL 候选保存为合格采集。
原生 Recorder CLI 仍可按原有方式保存原始证据。

“已保存 RAW”与“可直接训练”分别显示。现有 F_fb 验证、`training_ready=False`
和 RAW quarantine 语义保持，网页不会改写真实数据的训练资格。

## 进程与文件

- 网页服务仅监听 `127.0.0.1`，不启用重载器。
- Recorder、相机、预览由网页后台单一实例持有；控制端为独立子进程，保留原生窗口。
- 低频命令带有效期和确认回执，磁盘读写在后台 IPC 线程进行。
- 新的停止请求会取消更早排队的启用请求；不会将 A 的切换语义当作网页重试接口。
- 网页刷新或关闭标签页保留后台会话。后台服务退出时先请求停止；控制子进程也检查父进程退出并走设备清理流程。
- 原生 SDK/显示驱动阻塞的行为仍需现场验证；网页停止不是物理急停。

默认工位配置：`recording/ui/station.json`。
控制端日志与 IPC：`recording/ui/sessions/<session-id>/`。
正式数据仍在工位配置的 RAW 目录；原有 MuJoCo 会话日志路径保持。
网页退出不会强制保存尚未确认的数据。

## 验证边界

离线测试覆盖 Flask API、录制/重录/保存、JPEG 预览、回放帧、参考图、状态门、
停止执行顺序、单侧 SDK 异常和 IPC 超时/停止优先级，不连接机器人。
真实设备的 C/A/D、USB 双相机性能、原生窗口和持续录制需要现场联调。

### 本轮离线结果

329 项通过（包含连接保持归位、MODE7 恢复和重录错误恢复的回归）。回环 UDP 两项因执行环境禁止创建 socket 未运行；既有启动 J6
配置断言不一致的一项未纳入本轮回归。既有曝光/增益测试与 Biyi 配置不一致，
本改动保留 Biyi 实际参数，未为通过旧断言而调整硬件配置。

该执行环境也禁止监听本地 HTTP 端口，且浏览器策略不允许打开 `file://` 预览。
因此服务启动与实际浏览器视觉联调应在数采电脑终端中运行上述命令完成。

### 原地接管离线验收

在 `--demo` 工作台，从关闭设备状态选择「从当前状态接管并录制」，确认模拟场景安全，再确认 AVP 中立姿态和任务指令。两个模拟纠正按钮各产生一个观测和一个人工指定的动作。等待、建立锚点和结束不会写入样本。写盘失败会撤权并丢弃候选片段。模拟源不打开 SDK、相机或推理发送器，保存的数据始终标记为不可训练。

真机入口保持锁定。启用前需要设备级互斥和双方认可的一次性交接机制，证明原推理发送器已退出、队列已作废、所有控制端和相机已释放，并阻止其重新占用。还需要经验证的当前关节反馈、同一会话的新 AVP 锚点，以及控制端对第一条人工动作与录制边界的确认。单独的进程状态、页面确认、旧快照均不足以证明这些条件。

RAW 媒体目录的 metadata.json 记录 episode_source。curated metadata.json 保留同名字段。外部训练导入器可读取以下命令的 JSON Lines，每条覆盖一个 episode。window_start_ranges 是左闭右开的起点范围，窗口长度为 horizon。不可训练或模拟数据给出空范围。无来源的旧记录显示 unknown。

```bash
python -m sg100_teleop.data_collection.training_manifest --horizon 8 recording/vla_curated/episode_000000
```

### 同机运动仲裁

两个仓库共同导入 `sg100_teleop.control.station_authority`。运动入口使用固定路径 `/var/lib/biyi-motion/station-v1`，与工作目录、用户环境变量和设备地址无关。稳定 inode 的 flock 防止并发获得权限，fsync 后原子替换的状态绑定内核 boot_id、进程启动时刻和持有者。仅进程退出、锁空闲、存储缺失或超时均不能将工位转为 idle。目录应由工位管理员管理，并防止运行期间更换锁 inode。协议针对配套软件入口；未接入的厂商 SDK、其他程序和其他主机须另行隔离。

未预置的工位拒绝启动运动。此版本没有自动初始化、自动解锁或现场恢复按钮。真机客户端退出时执行原有停止与设备释放，状态保持待恢复；完成现场停稳与设备释放适配、恢复规程验收之前，不能把此开发分支用于日常真机示教。物理急停和显式紧急停止按原机制处理。模拟发出的单次交权凭据只供指定接收进程使用，5 秒后失效。持有者被强杀时保留最后持久化的状态，不记录关节、图像或模型动作。

离线复现示例（从 AVP 工作树执行，路径按两套本地 checkout 配置）：

```bash
BIYI_INFERENCE_REPO=/home/heymandex2025/pi05-station-authority /data/projects/VisionProTeleop/.venv/bin/python -m pytest -q sg100_teleop/tests/test_station_authority.py
PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 HF_DATASETS_OFFLINE=1 \
PYTHONPATH=/home/heymandex2025/heymandex-vla-data-engineering/src:. \
VLA_EXPORT_REPO=/home/heymandex2025/heymandex-vla-data-engineering \
AVP_TEST_PYTHON=/data/projects/VisionProTeleop/.venv/bin/python \
VLA_LEROBOT_PYTHON=/data/projects/vla_ws/openpi/.venv/bin/python \
/home/heymandex2025/heymandex-vla-data-engineering/.venv/bin/python -m pytest -q sg100_teleop/tests/test_local_lerobot_bridge.py
```

`python -m sg100_teleop.tools.lerobot_episode_sources EXPORT_DIR` 从外部 exporter 的 export_provenance.jsonl 与原 curated metadata 生成 JSON Lines，按 split、episode_index 和半开源行区间保留来源。需要在原 curated 目录可读时生成并随导出保存。离线导出测试使用临时测试清单，不授予模拟数据训练资格。
