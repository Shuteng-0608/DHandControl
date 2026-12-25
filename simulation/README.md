# 用 Python 运行 DHandControl 的 MuJoCo 仿真

第一次使用头显时请按仓库首页的[启动检查](../README.md#track)、[标定步骤](../README.md#calibrate)、[轨迹录制](../README.md#record)和[回放检查](../README.md#replay)操作。这里集中说明各个 Python 入口和仿真参数。

在已配置的 Ubuntu 主机上，仿真、回放、Vision Pro 采集和标定都使用 Conda 环境 `DHand`。第一次在其他机器上使用请先看[环境和测试](#环境和测试)。

```bash
cd ~/DHandControl
conda activate DHand
```

下面的路径都从仓库根目录开始。模型、21 个 OBJ 网格、输入示例和仿真代码均在仓库内。离线回放无需头显、串口、ROS 或原来的仿真目录。

## 运行控制器并回放

`DHandControl/scripts/mh6_teleop_run.py` 负责接收骨架、应用人手标定、滤波和求解。`--mujoco` 将控制器的九路位置目标送进仿真。下列命令任选一条。

```bash
# 默认播放约 30 秒，显示 21 个关节的解析姿态
python DHandControl/scripts/mh6_teleop_run.py --mujoco

# 第一视角抓放示例，整手随腕部移动，相机随头部移动
python DHandControl/scripts/mh6_teleop_run.py --mujoco --first-person

# 选择握拳录制和对应标定，在有方块的场景中计算接触
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --replay-session recordings/grasp_01.npz \
  --mapping-calibration recordings/mapping_guided_02.json

# SSH 终端不打开窗口，快速计算完整录制
python DHandControl/scripts/mh6_teleop_run.py --mujoco --headless
```

| 参数 | 作用 |
| --- | --- |
| `--replay-session` | 选择输入录制。默认 `recordings/teleop_01.npz`，第一视角默认 `recordings/first_person_demo.npz` |
| `--follow-wrist` | 从第一帧开始跟随右腕的位置与旋转。用 `--follow-wrist position` 只平移。可以加 `--interaction` |
| `--wrist-scale 0.5` | 手腕平移增益。默认 1，此例将位移减半。转角和手指映射不变 |
| `--first-person` | 工作台、碰撞、腕部跟随和头部视角。缺少头部数据时使用固定相机 |
| `--avp-video` | 将第一视角视频送到实时 `--avp-ip`，详见[回传步骤](../README.md#avp-video)。默认关闭，不能与录制回放同用 |
| `--mapping-calibration` | 读取标定 JSON。回放时默认 `recordings/mapping_guided_02.json`，实时输入时省略可重新标定 |
| `--interaction` | 让执行器驱动关节并计算接触。可加 `--show-collision` 显示碰撞几何体 |
| `--headless` | 不开窗口。回放时跳过等待，保留录制时间间隔用于仿真 |
| `--replay-loop` | 循环回放，关闭窗口或按 Ctrl+C 结束 |

图形窗口显示在运行命令的主机上。通过 SSH 在该 Ubuntu 用户已登录的桌面上显示窗口，可运行 `DISPLAY=:0 python DHandControl/scripts/mh6_teleop_run.py --mujoco`。

可用 `--calibration-session` 从标定录制中读取参数。旧版标定缺少 M4 时会保持 M4 初值，汇总的 `unconfigured` 会列出缺失字段。要查看控制器的全部选项，运行 `python DHandControl/scripts/mh6_teleop_run.py --help`。

## Vision Pro 实时控制

首次使用请先看[实时右腕和视角](../README.md#wrist)。工作台示例将橙色方块放在初始手位左侧，绿色平台再向左约 16 厘米。桌面网格间距 5 厘米。第一帧设定起始手位和视角，启动后先保持自然姿态再移动。`--first-person` 不会自动把画面发到头显。

保持页首的 `DHand` 环境，检查解释器和采集库。

```bash
python -c "import sys, mujoco, scipy; from avp_stream import VisionProStreamer; print(sys.executable, 'MuJoCo', mujoco.__version__, 'AVP OK')"
```

在头显中启动 Tracking Streamer，确保电脑与头显网络互通。以下是首页第 5 步的直接标定方式。若按首页第 4 步单独标定过，直接用第二条命令，并把 `user02` 换成 `user01`。把示例地址替换成头显实际 IP。`--avp-ip` 和 `--replay-session` 只能选一个。

```bash
# 首次按提示分阶段标定，保存个人标定后进入仿真
python DHandControl/scripts/mh6_teleop_run.py --mujoco \
  --avp-ip 192.168.8.141 \
  --save-mapping-calibration results/mujoco/user02/mapping.json \
  --record-session results/mujoco/user02/full.npz

# 下次读取个人标定，直接进入方块接触场景
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --avp-ip 192.168.8.141 \
  --mapping-calibration results/mujoco/user02/mapping.json
```

按提示完成自然位、握拳、拇指掌内转动、拇指抬离掌面、四组对指和自然位复核。可用 `--no-calibration-voice` 只看文字。使用 `--rate 30` 等参数设置目标采样率，`--record-session results/mujoco/user02/take01.npz` 可另存输入。保存标定或录制时请用新文件名。按 Ctrl+C 退出后检查终端的保存提示。示例标定来自既有 v3 录制，建议实时用自己的 v4 分阶段标定。

实时输入按本机接收时间检查新鲜度。重复读取 SDK 的同一包不会增加标定样本或触发控制。默认 250 ms 后显示失追并保持上一条目标，恢复后沿用原滤波与跳变限制。接触模式仍在上一目标下积分。设备持续发送内容相同的新包与静止手势无法仅凭坐标区分。

单独保存轨迹使用 [`visionpro_session.py record --record-head`](../README.md#record)。每个有效手部帧可保存对应的头部位姿，不录音或录屏。离线测试用 [`--replay-session`](../README.md#replay) 替换 `--avp-ip`，去掉 `--avp-video` 和录制输出参数。保留同一标定和场景配置。

## 手动控制和查看模型

无需运行遥操作程序。根据用途单独运行下面的一行。

```bash
# 调整关节角度，读取 simulation/config/active_angles.json
python simulation/run_simulation.py

# 以 0～1 的工作空间坐标调节掌部，读取 simulation/config/workspace_example.json
python simulation/run_simulation.py --palm-input workspace

# 手动调节角度并观察自由方块，按 R 复位
python simulation/run_interaction.py

# 运行中指接触演示并显示碰撞几何体
python simulation/run_interaction.py --demo --show-collision
```

`--input` 可覆盖手动模式的输入文件。以上命令均支持 `--headless`，手动接触测试可加 `--seconds 3`。遥操作时请通过录制或头显控制手，不使用滑条改指令。

### 只看 XML 模型

如果只想查看 XML 中的网格、关节和执行器，可直接打开 MuJoCo 自带的查看器。此命令需要图形桌面，不加载 DHandControl 的标定、闭链求解与限位检查，也不会播放录制。

```bash
python -m mujoco.viewer --mjcf=simulation/models/metamorphic_hand/coupled_hand.xml
```

### 角度和工作空间的单位

模型主动角以原机构的度数输入。工作空间模式只有掌部使用 0～1 的三个坐标，手指仍以度数输入。

| Control 通道 | 角度模式 | 工作空间模式 |
| --- | --- | --- |
| palm_drive6 | arpha2，0～90.8° | u1，掌部内折 |
| palm_drive2 | arpha3，−180～0° | u2，拇指旋转意图 |
| palm_drive1 | arpha1，−23.6～0° | u3，条件侧向翻折 |

角度范围只给出单轴包络，实际姿态还需满足闭链与首段内折约束。固定使用 `closing_only` 和 `plus_acos`。u1 为零时另外两轴退化到平掌。无效 JSON 或 Control 目标会保持上一姿态，修改后可继续运行。单独加载 XML 不含上述软件校验。

## 程序入口与日志

在遥操作命令末尾加 `--debug-log` 和日志路径，即可逐帧检查控制目标、关节角和接触结果。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction --headless \
  --replay-session recordings/grasp_01.npz \
  --mapping-calibration recordings/mapping_guided_02.json \
  --debug-log results/mujoco/grasp_01.jsonl
```

- `--mujoco` 与 `--enable-hardware`、`--solver-only` 互斥。真机入口和协议保留。仿真只接收 `SIMULATED_NOT_SENT`，不构造串口发送器。
- `--debug-log` 每帧保存原始映射、求解器结果、九路位置和 `simulation`。后者记录 `command_deg`、`target_qpos_rad`、`qpos_rad` 和 `time_s`。关节顺序在首帧 `joint_names`，接触模式另有物体位置和累计接触采样数。日志重名会覆盖，建议使用新路径。
- 汇总的 `palm_held_frames` 是控制器整组保持掌部的次数，五指与 M4 仍可更新。`bridge_rejected_frames` 为仿真转换失败数。若控制器目标与模型不一致，程序会报错退出，避免悄悄换分支。
- 姿态模式按解析解更新 21 个关节。接触模式只给执行器写目标，用 MuJoCo 推进关节和物体。两者的真实运动可以不同。方块接触采样数按物理子步和触点累计，一次接触可以对应大量采样。

## 环境和测试

这台 Ubuntu 主机已装好全部依赖，可直接运行测试。新机器在仓库根目录执行下面的命令，已有 Python 3.11 的 `DHand` 环境时跳过第一行。

```bash
conda create -n DHand python=3.11 pip
conda activate DHand
python -m pip install -r requirements-dhand.txt
python -m pip check
```

下次打开终端只需重新激活 `DHand`。控制器测试中的固件用例还需 g++，使用模拟驱动离线执行。

```bash
conda activate DHand
python -m unittest discover -s DHandControl/tests
python -m unittest discover -s simulation/tests
```

[运行链路与单位](docs/ARCHITECTURE.md) · [迁移验证](docs/INTEGRATION.md) · [历史来源](docs/PROVENANCE.md)
