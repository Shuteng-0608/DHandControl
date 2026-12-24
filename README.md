# MH6 右手遥操作与 MuJoCo 仿真

## 用 Python 启动仿真

在这台 Ubuntu 主机上打开终端，进入项目并激活已有的 Python 3.11 环境。每个新终端只需执行一次。

```bash
cd ~/DHandControl
source ~/.venvs/dhand-oneway/bin/activate
```

### 播放已有录制

运行控制器原本的遥操作程序，加 `--mujoco` 让九路目标驱动仿真手。默认播放 `recordings/teleop_01.npz`，约 30 秒后自动关闭窗口。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco
```

### 看握拳时手与方块的接触

`--interaction` 打开接触场景，`--replay-session` 选择动作，`--mapping-calibration` 选择人手标定文件。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --replay-session recordings/grasp_01.npz \
  --mapping-calibration recordings/mapping_guided_02.json
```

### 用 Vision Pro 实时控制

把示例 IP 换成头显实际地址，首次启动按提示做标定。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --avp-ip 192.168.8.141
```

### 手动调试

按需任选一行。第一行用 Control 滑条调角度，第二行运行中指接触演示。

```bash
python simulation/run_simulation.py
python simulation/run_interaction.py --demo --show-collision
```

SSH 无图形界面时，在命令末尾加 `--headless`。仿真模式与 `--enable-hardware` 互斥，不向真机发送指令。使用仿真时请保持在 `codex/mujoco-teleop` 分支，无需执行下方切换实机分支的步骤。

[标定、回放、模型查看与环境安装](simulation/README.md) · [移植验证记录](simulation/docs/INTEGRATION.md)

## 原有控制器和实机操作

以下实机流程沿用 **`codex/teleop-atomic-oneway`**。电脑从 Apple Vision Pro（AVP）获取右手骨架，计算五指电缸 F1～F5、手掌 M1～M3 和拇指偏转 M4 的位置目标，通过 USB 转 RS485 发给 ESP32。运动循环使用 `atomic_oneway`，每帧发送一个 64 字节的九路报文。

**第一次装机先完成第 1、2 步。** 只用仓库里的文件就能验证环境、Mapping、Solver 和九路目标生成。准备好 AVP 后做第 3 步，连接机械手前看第 4 步。**只有第 5 步的命令会启动实机运动。**

## 1. 克隆分支并创建环境

准备 Git 和 Miniconda 或 Anaconda。Linux 使用已启用 Conda 的终端，Windows 可使用 Anaconda PowerShell Prompt。以下命令均从仓库根目录运行，路径相对 README 所在目录。遥操作入口直接使用 Python，无需安装 ROS。

首次克隆时执行以下命令。若仓库要求登录，使用有访问权限的 GitHub 账号。

```bash
git clone --branch codex/teleop-atomic-oneway --single-branch https://github.com/Shuteng-0608/DHandControl.git
cd DHandControl
git branch --show-current
```

已有仓库的电脑可在工作区干净时执行以下命令。新克隆的电脑直接跳到创建环境。

```bash
git fetch origin codex/teleop-atomic-oneway:refs/remotes/origin/codex/teleop-atomic-oneway
git switch codex/teleop-atomic-oneway
git pull --ff-only origin codex/teleop-atomic-oneway
```

用 [environment.yml](environment.yml) 创建 Python 3.12 环境。首次安装会下载 AVP 的视频、网络和仿真依赖，等待 Conda 和 pip 都完成。

```bash
conda env create -f environment.yml
conda activate mh6
python -m pip check
python -c "from avp_stream import VisionProStreamer; from pymodbus.client import ModbusSerialClient; import serial, numpy; print('MH6 imports OK')"
```

看到 `No broken requirements found.` 和 `MH6 imports OK` 后继续。下次打开终端时进入仓库并运行 `conda activate mh6` 即可。

- 若这台电脑已有需保留的同名环境，用 `conda env create -n mh6-oneway -f environment.yml`，之后激活 `mh6-oneway`。
- 若已有专用 Python 3.12 环境，可在激活后运行 `python -m pip install -r requirements-teleop.txt`。该文件合并离线分析、AVP 和串口依赖，固定了本分支用到的 `avp_stream==2.51`、`pymodbus==3.15.0`、`pyserial==3.5`。
- 仅在电脑上做离线分析时，可单独安装 [requirements-offline.txt](requirements-offline.txt)。第 2 步无需连接硬件。

## 2. 用仓库自带的 599 帧握拳录制验收

运行下面两行，每行是一条完整命令。第一行快速回放，第二行核对帧数、九路目标及模拟状态。

```bash
python DHandControl/scripts/mh6_teleop_run.py --replay-session recordings/grasp_01.npz --mapping-calibration recordings/mapping_guided_02.json --replay-no-wait --debug-log results/quickstart/grasp.jsonl
python -c "import json; rows=[json.loads(line) for line in open('results/quickstart/grasp.jsonl', encoding='utf-8')]; assert len(rows)==599 and all(r['execution']['status']=='SIMULATED_NOT_SENT' and r['execution']['packet'] and len(r['control']['positions'])==9 for r in rows); print('OK: 599 frames, 9 channels, simulation only')"
```

预期看到 `Replay teleoperation phase completed.` 和 `OK: 599 frames, 9 channels, simulation only`。此处用 [仓库内含 M4 参数的标定](recordings/mapping_guided_02.json) 验证软件链路。实机请使用当前操作者的标定。去掉 `--replay-no-wait` 可按录制时间回放。

## 3. 连接 AVP，标定并预览

让 AVP 与电脑接入互通的局域网，在头显中启动 Tracking Streamer，允许手部追踪并保持右手可见。把下文所有 `192.168.8.141` 换成头显本次显示的 IP。先检查右手数据。

```bash
python DHandControl/scripts/visionpro_stream.py --avp-ip 192.168.8.141 --duration 10
```

确认 `frames` 递增，移动手指时 `thumb_tip`、`index_tip` 坐标跟着变化。等程序退出后再标定。

```bash
python DHandControl/scripts/visionpro_session.py record --avp-ip 192.168.8.141 --mode calibration --rate 90 --calibration-move-seconds 4 --output recordings/calibration_local.npz --mapping-output recordings/mapping_local.json
```

按提示自然放松，握拳两次，拇指沿掌面内旋两次，拇指抬离掌面两次，再与食指、中指、无名指、小指依次对指，最后回到自然位。每个动作到位后保持，听到自然张开再放松。缺少音频播放器时按终端文字操作，也可加 `--no-calibration-voice`。

标定通过后保存原始采样 `calibration_local.npz`、人手参数 `mapping_local.json` 和报告 `mapping_local.report.json`。再次标定时请换一组文件名，并同步修改后续命令的 `--mapping-calibration`。仅返回自然位失败时可按[分阶段标定说明](docs/mh6_guided_calibration.md)使用 `--resume-calibration` 补做验证。

先在电脑上预览。观察 `Actuator preview (not sent)` 中的九路目标，确认张开、握拳、对指和抬拇指时的变化。按 Ctrl+C 退出。

```bash
python DHandControl/scripts/mh6_teleop_run.py --avp-ip 192.168.8.141 --mapping-calibration recordings/mapping_local.json --rate 90 --control-transport atomic_oneway --debug-log results/quickstart/preview.jsonl
```

## 4. 核对控制板、串口和起始位置

**固件。** 本分支与 `codex/teleop-atomic-ack` 共用一套 ESP32 固件。已经刷入这套固件的控制板换电脑时可直接复用。旧版和 V2.0.4 接触抓持版使用不同的协议标识。需要烧录时，在 Arduino IDE 安装 ESP32 开发板支持，打开[本分支 DH6Modbus.ino](DHandControl/DH6Modbus/DH6Modbus.ino)，按实际板型和烧录口编译上传。确认电缸协议与这套固件匹配。[通信协议和固件检查](docs/mh6_atomic_transport.md)

**串口。** 接上 USB 转 RS485 控制线，运行下列命令。通过拔插前后的端口差异找到控制口，关闭串口监视器和其他占用它的程序。主机链路使用 115200、8E1。

```bash
python -m serial.tools.list_ports -v
```

Linux 下文以 `/dev/ttyUSB0` 为例。Windows 把整段端口名换成实际的 `COM5` 等。Ubuntu 若提示 `Permission denied`，先用 `ls -l /dev/ttyUSB0` 查设备组。设备属于 `dialout` 时运行 `sudo usermod -aG dialout "$USER"`，注销并重新登录，再激活环境。

**位置。** 对照[本分支的硬件配置](DHandControl/config/mh6_hardware.json)核实各轴实际行程和当前位置。下表数值均为执行器协议位置单位。复制其他分支的命令时，尤其留意 M2 初始位和 M4 端点。

| 通道 | 初始位置 | 配置范围 | 单帧位置阈值 |
|---|---:|---:|---:|
| F1～F5，每指 | 20 | 20～1950 | 150 |
| M1 | 247 | 247～1000 | 40 |
| M2 | 500 | 120～500 | 50 |
| M3 | 500 | 401～500 | 20 |
| M4 | 200 | 200～400 | 30 |

如实机行程不同，先按设备实测值配置，再做预览。可复制该 JSON 文件并在预览和实机命令中同时指定 `--hardware-config 自己的文件路径`。人手标定只决定动作归一化，电机行程和初始位由硬件配置决定。

可单独运行以下只读检查。查看日志中 `sample.valid` 为真的 `sample.data.current_position`，核对 F1～F5 和 M1～M4，确认九路都有有效读数。输出路径需使用新文件名，等待检查结束后再启动遥操作。

```bash
python DHandControl/scripts/mh6_feedback_read.py --port /dev/ttyUSB0 --feedback-rate 10 --duration 10 --output results/quickstart/idle_01.jsonl
```

## 5. 实机单向遥操作

**以下命令会驱动机械手。** 确认九路已处于配置初始位，操作者右手放松，机械手周围留有活动空间。参数 `--confirm-initial-position` 表示操作者已核实位置。程序启动时会检查固件能力寄存器 50～52 是否为 `[0x4D36, 1, 3]`，再依次清除五指错误，随后开始发送。程序不会自动回初始位。

Linux 示例，使用前替换 IP 和串口。

```bash
python DHandControl/scripts/mh6_teleop_run.py --avp-ip 192.168.8.141 --mapping-calibration recordings/mapping_local.json --port /dev/ttyUSB0 --rate 90 --control-transport atomic_oneway --enable-hardware --no-feedback --confirm-initial-position
```

Windows PowerShell 示例，假设控制口为 `COM5`。

```powershell
python DHandControl/scripts/mh6_teleop_run.py --avp-ip 192.168.8.141 --mapping-calibration recordings/mapping_local.json --port COM5 --rate 90 --control-transport atomic_oneway --enable-hardware --no-feedback --confirm-initial-position
```

- `--rate 90` 是目标发送频率。可改为 `--rate 50` 或 `--rate 30`。位置阈值按帧计算，改变频率也会改变每秒允许的累计位移。
- `--no-feedback` 关闭运行中的状态轮询。单向模式下 `HOST_WRITTEN_UNCONFIRMED` 仅表示主机完成写入，电机是否接收或到位需要另行核实。
- **Ctrl+C** 结束主机发送并关闭串口，已经发出的动作可能继续完成。需要停止运动时使用设备的停机措施。

## 日志与常见问题

实机默认写入 `results/hardware_send_only/live_时间戳.jsonl`，终端的 `Command log` 会显示本次路径。每行包含 `frame_index`、`timestamp`、`raw_mapping`、`solver`、`control.positions` 和 `execution`。首帧另存 `hardware_config` 与 `runtime_config`。指定 `--debug-log` 时同名日志会被覆盖。若还需要原始手部骨架，可在启动时加 `--record-session recordings/hand_01.npz`，按 Ctrl+C 正常结束保存。

| 现象 | 先检查 |
|---|---|
| 找不到脚本或配置 | 用 `git branch --show-current` 核对分支，在能看到 `environment.yml` 的仓库根目录执行 |
| 导入失败、提示不支持 `device_id` | 用 `python -c "import sys; print(sys.executable)"` 核对环境，再用该 Python 安装 `requirements-teleop.txt` |
| Linux 导入 OpenCV 时缺少 `libGL.so.1` | Ubuntu 可安装 `sudo apt install libgl1`，再执行第 1 步的导入检查 |
| AVP 无数据 | 复查头显 IP、应用状态、手部追踪权限和局域网连通性，重新执行第 3 步的坐标检查 |
| 提示缺少 M4 标定 | 用本分支重新完成拇指内旋和抬离掌面两个阶段，检查传入的是新生成的 Mapping JSON |
| `atomic control firmware mismatch` 或清错失败 | 核对控制口、固件版本、供电、接线和电缸 ID。能力检查或清错失败时程序退出 |
| 提示参数无法识别 | 此分支支持 `atomic_oneway`。其他分支上的 `--lock-palm`、`--finger-bend-gain`、`--m4-gain`、`--record-feedback` 等选项在这里不可用 |

## 代码与实验资料

- [遥操作主入口](DHandControl/scripts/mh6_teleop_run.py) · [AVP 录制与标定](DHandControl/scripts/visionpro_session.py) · [九路位置保护](DHandControl/scripts/mh6_actuator_preview.py)
- [向内工作空间与固定 plus 分支](docs/mh6_inward_workspace.md) · [原子通信比较](docs/mh6_atomic_transport.md) · [独立反馈读取](docs/mh6_feedback_io.md)
- [历史实验、Solver 统计与录制示例](docs/mh6_historical_examples.md)保留早期分支的复现说明。新电脑按本页安装即可。
