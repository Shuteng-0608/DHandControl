# 在 DHandControl 里运行 MuJoCo

从仓库根目录运行。所有模型、21 个 OBJ 网格、输入示例和运行代码均在本仓库。无需原来的仿真目录、额外的 Git 工作树、ROS、串口或机械手。

## 直接看效果

```bash
cd ~/DHandControl

# 打开窗口，按原速度回放约 30 秒
./run_mujoco.sh

# 带方块和支架，按执行器目标推进接触动力学
./run_mujoco.sh --interaction --replay recordings/grasp_01.npz

# SSH 无窗口验收，快进完整录制
./run_mujoco.sh --headless
./run_mujoco.sh --interaction --headless --replay recordings/grasp_01.npz
```

图形窗口在运行命令的电脑上显示。远端桌面终端可以直接运行，纯 SSH 会话请使用 `--headless`。在这台 Ubuntu 主机上，如需从 SSH 把窗口显示在该用户已登录的桌面，可在命令前加 `DISPLAY=:0`。回放完成会关闭窗口，`--replay-loop` 可循环，关闭窗口或按 Ctrl+C 结束。

默认回放 `recordings/teleop_01.npz`，使用 `recordings/mapping_guided_02.json`。另有 `grasp_01.npz`、`opposition_01.npz`、`tripod_pinch_01.npz` 等。可以用 `--mapping` 指定另一份人手标定，或用 `--calibration-session` 读取标定录制。旧版不含 M4 的标定会保持 M4 初值，汇总的 `unconfigured` 会列出缺失字段。

## 实时右手

在 Vision Pro 中启动 Tracking Streamer，确认电脑和头显可以互通。将下例中的地址改成头显显示的实际 IP。

```bash
# 首次按提示做分阶段标定，随后直接控制仿真
./run_mujoco.sh --avp-ip 192.168.8.141 \
  --save-mapping-calibration results/mapping_local.json

# 以后复用个人标定，并打开接触场景
./run_mujoco.sh --avp-ip 192.168.8.141 \
  --mapping results/mapping_local.json --interaction
```

按提示完成自然位、握拳、拇指掌内转动、拇指抬离掌面、四组对指和自然位复核。可用 `--no-calibration-voice` 只看文字。使用 `--rate 30` 等参数设置目标采样率，`--record-session results/live_01.npz` 可另存输入。保存标定或录制时请用新文件名。示例标定来自既有 v3 录制，建议实时用自己的 v4 分阶段标定。

实时输入按本机接收时间检查新鲜度。重复读取 SDK 的同一包不会增加标定样本或触发控制。默认 250 ms 后显示失追并保持上一条目标，恢复后沿用原滤波与跳变限制。接触模式仍在上一目标下积分。设备持续发送内容相同的新包与静止手势无法仅凭坐标区分。

## 手动控制

| 命令 | 输入与用途 |
| --- | --- |
| `./run_mujoco.sh pose` | 角度模式，改动并保存 `simulation/config/active_angles.json` 或使用 Control 滑条 |
| `./run_mujoco.sh pose --palm-input workspace` | 工作空间模式，读取 `simulation/config/workspace_example.json` |
| `./run_mujoco.sh interaction` | 手动角度输入、动力学和自由方块，按 R 复位 |
| `./run_mujoco.sh interaction --demo --show-collision` | 中指接触演示，显示碰撞几何体 |

`--input` 可覆盖手动模式的输入文件。以上命令均支持 `--headless`，手动接触测试可加 `--seconds 3`。遥操作时请通过录制或头显控制手，不使用滑条改指令。

模型主动角以原机构的度数输入。工作空间模式只有掌部使用 0～1 的三个坐标，手指仍以度数输入。

| Control 通道 | 角度模式 | 工作空间模式 |
| --- | --- | --- |
| palm_drive6 | arpha2，0～90.8° | u1，掌部内折 |
| palm_drive2 | arpha3，−180～0° | u2，拇指旋转意图 |
| palm_drive1 | arpha1，−23.6～0° | u3，条件侧向翻折 |

角度范围只给出单轴包络，实际姿态还需满足闭链与首段内折约束。固定使用 `closing_only` 和 `plus_acos`。u1 为零时另外两轴退化到平掌。无效 JSON 或 Control 目标会保持上一姿态，修改后可继续运行。单独加载 XML 不含上述软件校验。

## 程序入口与日志

`run_mujoco.sh` 默认调用 `simulation/run_teleop.py`，后者固定选择主程序的 `--mujoco` 输出。也可使用已装依赖的 Python 直接运行下列命令。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --headless \
  --replay-session recordings/grasp_01.npz \
  --mapping-calibration recordings/mapping_guided_02.json \
  --debug-log results/mujoco/grasp_01.jsonl
```

- `--mujoco` 与 `--enable-hardware`、`--solver-only` 互斥。真机入口和协议保留。仿真只接收 `SIMULATED_NOT_SENT`，不构造串口发送器。
- `--debug-log` 每帧保存原始映射、求解器结果、九路位置和 `simulation`。后者记录 `command_deg`、`target_qpos_rad`、`qpos_rad` 和 `time_s`。关节顺序在首帧 `joint_names`，接触模式另有物体位置和累计接触采样数。日志重名会覆盖，建议使用新路径。
- 汇总的 `palm_held_frames` 是控制器整组保持掌部的次数，五指与 M4 仍可更新。`bridge_rejected_frames` 为仿真转换失败数。若控制器目标与模型不一致，程序会报错退出，避免悄悄换分支。
- 姿态模式按解析解更新 21 个关节。接触模式只给执行器写目标，用 MuJoCo 推进关节和物体。两者的真实运动可以不同。方块接触采样数按物理子步和触点累计，一次接触可以对应大量采样。

## 环境和测试

本机启动脚本会选择现有 Python 环境。可用 `DHAND_PYTHON=/path/to/python` 手动指定，遥操作还可通过 `DHAND_TELEOP_PYTHON` 单独指定。迁移到其他主机时，建议用独立的 Python 3.11 环境安装仿真依赖。

```bash
python -m pip install -r requirements-mujoco.txt
# 仅实时 AVP 需要
python -m pip install -r requirements-avp.txt
python -m unittest discover -s simulation/tests
```

本机完整测试使用 `~/.venvs/dhand-oneway/bin/python`，该环境还提供控制器离线测试需要的 SciPy、串口协议库等。原有硬件固件单元测试需 g++，在本机离线使用模拟驱动执行。

```bash
~/.venvs/dhand-oneway/bin/python -m unittest discover -s DHandControl/tests
~/.venvs/dhand-oneway/bin/python -m unittest discover -s simulation/tests
```

[运行链路与单位](docs/ARCHITECTURE.md) · [迁移验证](docs/INTEGRATION.md) · [历史来源](docs/PROVENANCE.md)
