# MH6 右手遥操作与 MuJoCo 仿真

这个分支把 DHandControl 的九路控制目标送进 MuJoCo，驱动 21 个关节。只需在仓库根目录打开一个终端，直接运行 `DHandControl/scripts/mh6_teleop_run.py`。**运行仿真时保留 `--mujoco`，无需连接机械手或串口。**

| 想做什么 | 从哪里开始 |
| --- | --- |
| 没有头显，先看示例动作 | [准备环境](#prepare) → [播放示例](#demo) |
| 想看整只手移动、抓起方块 | [第一视角离线示例](#workbench) |
| 第一次使用 Vision Pro | [右手追踪检查](#track) → [分阶段标定](#calibrate) → [实时控制](#live) |
| 用手腕移动整只手、转头观察或把画面传回头显 | [右腕跟随与第一视角](#wrist) → [头显回传](#avp-video) |
| 已有自己的标定文件 | [检查右手追踪](#track) → [实时控制](#live) 或 [边操作边录制](#record)，不用重新标定 |
| 已有轨迹，想重放或看关节角 | [检查与回放](#replay) → [读取轨迹数据](#data) |
| 只想用滑条调角度 | [手动控制与 XML 查看器](simulation/README.md#手动控制和查看模型) |

<a id="prepare"></a>

## 1. 准备环境

### 已配好环境的 Ubuntu 主机

**离线仿真、Vision Pro 采集、标定、实时控制、录制和回放都使用同一个 Conda 环境 `DHand`。** 在 Ubuntu 桌面上打开终端，运行下面三行，确认最后一行输出 `codex/mujoco-teleop`。

```bash
cd ~/DHandControl
conda activate DHand
git branch --show-current
```

本机已安装 Python 3.11、MuJoCo 3.3.7、NumPy 2.2.6、SciPy 1.17.1 和 avp_stream 2.51。无需再切换环境或重复安装。SSH 会话若找不到 `conda`，先运行 `source ~/miniconda3/etc/profile.d/conda.sh`，再激活环境。

<details>
<summary>新电脑首次安装（Ubuntu，Python 3.11）</summary>

先安装 Miniconda 或 Anaconda。已有本分支源码时，直接进入仓库根目录。已有 Python 3.11 的 `DHand` 环境时，跳过 `conda create`。

```bash
git clone --branch codex/mujoco-teleop --single-branch https://github.com/Shuteng-0608/DHandControl.git
cd DHandControl
conda create -n DHand python=3.11 pip
conda activate DHand
python -m pip install -r requirements-dhand.txt
python -m pip check
```

[requirements-dhand.txt](requirements-dhand.txt) 包含仿真、头显采集和控制器测试所需的 Python 包。原实机分支的 `environment.yml` 和 `requirements-teleop.txt` 使用 Python 3.12 的依赖组合，请勿混装到 `DHand`。模型、网格、配置、标定语音和示例录制都在仓库内。

</details>

<a id="demo"></a>

## 2. 用示例检查仿真

先打开关节姿态窗口。默认播放 `recordings/teleop_01.npz`，使用 `recordings/mapping_guided_02.json`，约 30 秒后窗口自动关闭。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco
```

再看握拳和方块接触。`--interaction` 打开接触动力学，`--replay-session` 选择动作，`--mapping-calibration` 选择录制该动作时的人手标定。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --replay-session recordings/grasp_01.npz \
  --mapping-calibration recordings/mapping_guided_02.json
```

检查终端末尾的 `MuJoCo summary`。这段握拳示例应有 `frames` 为 599、`joints_moved` 为 21、`bridge_rejected_frames` 为 0、`hardware_enabled` 为 `false`。接触模式下 `interaction.hand_object_contact_samples` 大于 0 表示手碰到了方块。

**通过 SSH 运行**时，没有图形桌面可在命令末尾加 `--headless`。回放会跳过等待，仍用录制时间间隔计算运动。在已登录图形桌面的这台 Ubuntu 上，也可以用 `DISPLAY=:0 python DHandControl/scripts/mh6_teleop_run.py --mujoco` 把窗口显示在 Ubuntu 显示器上。

<a id="workbench"></a>

### 体验第一视角工作台

完成第 1 步后，直接在 Ubuntu 桌面终端运行。无需头显、个人标定或网络。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --first-person
```

默认播放 [first_person_demo.npz](recordings/first_person_demo.npz)，约 15 秒。先看右腕抬起并转动，再看机械手握住橙色方块、提起、左移约 16 厘米、放到绿色平台上并松开。手指来自仓库的 `grasp_01.npz`，手腕与头部位姿为合成轨迹。方块是自由物体，运动由接触和重力产生。原速回放结束时，`interaction.object_on_landing_stand` 应为 `true`。改变播放速度会改变接触结果。

<a id="track"></a>

## 3. 连接 Vision Pro 并检查右手

沿用第 1 步激活的 `DHand`，检查解释器路径包含 `envs/DHand`，并且能看到 `AVP OK`。这条命令只检查软件依赖，不连接头显。

```bash
python -c "import sys, mujoco, scipy; from avp_stream import VisionProStreamer; print(sys.executable, 'MuJoCo', mujoco.__version__, 'AVP OK')"
```

1. 让电脑和头显接入能互相访问的网络。在头显打开 Tracking Streamer，允许手部追踪，保持应用运行。
2. 记下应用显示的 IP。下文 `192.168.8.141` 仅为示例，所有 `--avp-ip` 都填头显当前地址。
3. 将右手放在头显能看见的位置，慢慢张开、握拳，再移动食指。先做 10 秒采集检查。

```bash
python DHandControl/scripts/visionpro_stream.py --avp-ip 192.168.8.141 --duration 10
```

看到 `frames` 持续增加，`thumb_tip`、`index_tip` 随手指移动后，等检查程序退出再继续。没有有效帧时先检查应用、权限、IP 和手部遮挡。

<a id="calibrate"></a>

## 4. 首次标定右手

标定把操作者的自然位和动作幅度转换成人手映射参数，不改电机行程。示例把个人数据保存在 Git 忽略的 `results/mujoco/user01/`，程序会自动创建目录。换人或重新标定时，换一个目录名，并在后续命令里同步修改。

### 4.1 启动标定

下面的命令单独做标定。跟随终端文字或语音操作，这一步不打开 MuJoCo 窗口。

```bash
python DHandControl/scripts/visionpro_session.py record \
  --avp-ip 192.168.8.141 --mode calibration --rate 30 \
  --output results/mujoco/user01/calibration.npz \
  --mapping-output results/mujoco/user01/mapping.json
```

提示结束后默认有 **3 秒**调整动作。看到“保持姿态，采样中”时停住，普通动作保持 **1.5 秒**，自然位保持 **3 秒**。听到“自然张开”再放松，动作之间有 2 秒回到自然位。动作来不及完成可加 `--calibration-move-seconds 4`，只看文字可加 `--no-calibration-voice`。

| 顺序 | 动作 | 次数 | 怎么做 |
| --- | --- | ---: | --- |
| 1 | 自然张开 | 1 | 手指自然放松，记住拇指位置，避免把五指绷直 |
| 2 | 握拳 | 2 | 每次从放松开始，慢慢握到舒适范围，五指都参与 |
| 3 | 拇指内旋 | 2 | 拇指沿掌面向掌心转，尽量少抬起 |
| 4 | 拇指抬离掌面 | 2 | 向掌面外抬起拇指，尽量少沿掌面旋转。这一步单独标定 M4 |
| 5 | 依次对指 | 每组 1 | 拇指依次与食指、中指、无名指、小指的指尖接近或相碰，每组之间按提示放松 |
| 6 | 回到自然位 | 1 | 回到第 1 步的姿态，尤其注意五指、拇指旋转和抬起的程度 |

### 4.2 确认成功再使用

终端应显示 `Saved mapping calibration` 和保存的帧数。运行下面的命令，确认输出中出现 `Staged calibration: complete`。中断或失败时也可能保存 NPZ，所以还要看完成状态。

```bash
python DHandControl/scripts/visionpro_session.py info \
  --input results/mujoco/user01/calibration.npz
```

| 文件 | 用途 |
| --- | --- |
| `calibration.npz` | 标定阶段的骨架、时间、动作标签和重试记录。单独标定时不含正式动作 |
| `mapping.json` | 实时控制和回放都用这份个人标定，建议与轨迹一起保留 |
| `mapping.report.json` | 记录各阶段和自然位复核。检查顶层 `passed` 是否为 `true` |

<details>
<summary>某阶段失败、只补做返回自然位，或从 NPZ 重新导出标定</summary>

动作幅度不足、保持不稳或有效帧过少时，程序自动重试当前阶段一次。仍失败则停止。若某个动作阶段未通过，请换新目录重新标定。

如果握拳、两种拇指动作和四组对指都已通过，**仅最后返回自然位未通过**，可用下列命令补做。保持最初的放松姿态，原文件会保留。这里假设失败时尚未生成 `mapping.json` 和报告。

```bash
python DHandControl/scripts/visionpro_session.py record \
  --avp-ip 192.168.8.141 --mode calibration --rate 30 \
  --resume-calibration results/mujoco/user01/calibration.npz \
  --output results/mujoco/user01/calibration_retry.npz \
  --mapping-output results/mujoco/user01/mapping.json
```

如果完整标定的 JSON 遗失，可以离线从**通过验证的** NPZ 重新导出。通过补采完成时，把输入换成 `calibration_retry.npz`。导出后用 `mapping_restored.json` 替换后续命令中的 `mapping.json`。

```bash
python DHandControl/scripts/visionpro_session.py calibrate \
  --input results/mujoco/user01/calibration.npz \
  --output results/mujoco/user01/mapping_restored.json
```

独立标定和导出命令默认拒绝同名输出。详细规则见[分阶段标定和返回检查](docs/mh6_guided_calibration.md)。

</details>

<a id="live"></a>

## 5. 复用标定，实时控制仿真

确认当前终端已激活 `DHand`，按[第 3 步](#track)检查右手追踪。保持 Tracking Streamer 运行，先以自然位进入画面。使用自己的 `mapping.json` 会跳过标定，直接进入仿真。需要边操作边保存轨迹时，可跳到第 6 步。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco \
  --avp-ip 192.168.8.141 --rate 30 \
  --mapping-calibration results/mujoco/user01/mapping.json
```

依次试放松、握拳、内旋、抬拇指和对指。观察手指和掌部是否跟随，终端应出现 `Actuator preview (not sent)`。加 `--interaction` 可以尝试与方块接触。按 Ctrl+C 或关闭窗口退出，再启动下一条命令。

<a id="wrist"></a>

### 让整只机械手跟随右腕

使用第 4 步的标定。开始前看向前方，右手自然放在视野中间，等进入遥操作后再移动。**第一帧有效的遥操作数据设定当前起点**。重新启动可重新定起点，无需重做手指标定。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --follow-wrist \
  --avp-ip 192.168.8.141 --rate 30 \
  --mapping-calibration results/mujoco/user01/mapping.json
```

- `--follow-wrist` 跟随右腕的三维位移和旋转。只要平移就写 `--follow-wrist position`。省略腕部和第一视角选项时基座固定。
- 默认平移比例为 1。加 `--wrist-scale 0.5` 后，手腕移动 10 厘米对应基座目标移动 5 厘米。旋转角和手指动作不缩放。
- 先向右、向上、向前各移动少许，再转腕、握拳。失追时保持上个腕部目标，间隔达到 `--tracking-timeout`（默认 0.25 秒）后，恢复的第一帧在保持位置重新对齐，避免突然跳动。

### 从第一视角操作并保存轨迹

`--first-person` 自动启用腕部跟随、接触动力学和工作台。转头或移动头部会改变视角，手腕仍在同一工作台坐标系里运动。保持手不动转头时，手不会跟着相机走。下面的命令只在电脑上显示画面。把示例 IP 换成你的头显地址，文件名每次换新。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --first-person \
  --avp-ip 192.168.8.141 --rate 30 \
  --mapping-calibration results/mujoco/user01/mapping.json \
  --record-session results/mujoco/user01/desk01.npz \
  --debug-log results/mujoco/user01/desk01.live.jsonl
```

控制台出现 `Entering mapping loop` 后，先抬腕，向左靠近橙色方块，慢慢握合、提起，移到绿色平台再张开。接触模式会受阻力和重力影响。按 Ctrl+C 一次并等保存结束。`--first-person` 配合 `--record-session` 自动保存有效手部帧对应的头部位姿。只采集输入可直接用[第 6 步](#record)的 `--record-head`。

<a id="avp-video"></a>

### 可选，将第一视角画面回传给 Vision Pro

先完成第 3 步追踪检查。保持 Tracking Streamer 前台运行，使用当前局域网 IP。在第 5 步的第一视角命令上加 `--avp-video` 即可。下面是不用电脑弹窗的原生命令，适合本机的 NVIDIA 显卡和 SSH 终端。

```bash
MUJOCO_GL=egl python DHandControl/scripts/mh6_teleop_run.py --mujoco --first-person \
  --avp-ip 192.168.8.141 --rate 30 --avp-video --headless \
  --mapping-calibration results/mujoco/user01/mapping.json
```

想在 Ubuntu 桌面同时看窗口时，去掉 `MUJOCO_GL=egl` 和 `--headless`。这条链路通过同一个 `avp_stream` 实例收取骨架、发回 MuJoCo 渲染的 **960×540 单目视频**，目标 30 帧/秒。无需桌面录屏、相机或麦克风。头显需要接收 WebRTC 视频，`AVP video ready` 只说明发送端已启动。退出时看 `avp_video.callback_frames`，为 0 表示 SDK 未请求视频帧。

回传必须显式启用并提供 `--avp-ip`，离线回放不会发送画面。已在 Ubuntu 本机进行 H.264、VP8 收发解码验证。真实头显的显示和局域网时延待实测。

<details>
<summary>可选流程，首次标定后直接进入仿真并录制</summary>

完成自然位复核后才会打开窗口。`--save-mapping-calibration` 用于**写入**新标定，`--mapping-calibration` 用于**读取**已有标定。此处单独使用 `user02`，后续复用时也要选它。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco \
  --avp-ip 192.168.8.141 --rate 30 \
  --save-mapping-calibration results/mujoco/user02/mapping.json \
  --record-session results/mujoco/user02/full.npz
```

这份 `full.npz` 会先保存标定检查点，退出时再保存正式动作。回放时指定同一目录的 `mapping.json`，只播放 `teleop` 阶段。

</details>

<a id="record"></a>

## 6. 录制一条轨迹

### 边操作仿真边记录骨架、控制指令和关节角

以下示例用第 4 步的个人标定。**每次录制先换新文件名**，例如下一次把录制和回放命令中的 `take01` 都改成 `take02`。遥操作入口的同名 NPZ 和 JSONL 可能被覆盖。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --avp-ip 192.168.8.141 --rate 30 \
  --mapping-calibration results/mujoco/user01/mapping.json \
  --record-session results/mujoco/user01/take01.npz \
  --debug-log results/mujoco/user01/take01.live.jsonl
```

1. 等窗口打开，看到 `Entering mapping loop` 和 `Recording raw hand session to` 后开始动作。`--rate 30` 是目标采样频率，实际帧数取决于追踪和处理速度。
2. 先放松约一秒，再握拳、保持、张开或完成需要的动作。只看姿态时可去掉 `--interaction`。
3. 回到自然位，在终端按 **Ctrl+C 一次**。等待 `Saved hand session` 和 `MuJoCo summary` 出现，确认文件路径后再关终端。未收到有效帧时不会生成动作 NPZ。

### 不启动仿真，单独录制右手和头部运动

用这条命令可以给离线测试录一段数据，无需事先标定。默认准备 3 秒，看到 `Recording teleop` 后开始，30 秒后自动保存。去掉 `--duration 30` 可改用 Ctrl+C 手动结束。默认只保存手部骨架，下面的 `--record-head` 会同时保存每个有效手部帧对应的头部位姿。它不采集视频或音频。录制文件包含空间轨迹，建议留在本机。

```bash
python DHandControl/scripts/visionpro_session.py record \
  --avp-ip 192.168.8.141 --mode teleop --rate 30 --duration 30 --record-head \
  --output results/mujoco/user01/timed01.npz
```

建议先保持头和右手静止 2 秒，再左右、前后、上下各移动手腕约 15 厘米，转腕、握拳、张开。最后让右手保持在视野内且尽量不动，左右转头并低头。用第 7 步的 `info` 命令检查这个 NPZ。`Wrist span XYZ (m)` 是各方向的移动范围，`Head poses (teleop)` 是有效头部帧数与动作总帧数。没有头部数据时手部轨迹仍可单独回放。

<a id="replay"></a>

## 7. 检查并回放自己的轨迹

回放可直接在 `DHand` 环境执行。先确认 `hands` 为 `right`，`teleop` 的帧数大于 0，`span` 接近预期的动作时长。录制 `timed01.npz` 时把下面的输入文件名换成它。

```bash
python DHandControl/scripts/visionpro_session.py info \
  --input results/mujoco/user01/take01.npz
```

回放不需要头显。保留录制时的标定文件和场景参数，使用独立的回放日志，避免覆盖现场记录。

```bash
python DHandControl/scripts/mh6_teleop_run.py --mujoco --interaction \
  --replay-session results/mujoco/user01/take01.npz \
  --mapping-calibration results/mujoco/user01/mapping.json \
  --debug-log results/mujoco/user01/take01.replay.jsonl
```

- 只在 `--avp-ip` 和 `--replay-session` 中选一个。回放时不要带 `--record-session`。
- 自己的录制应显式提供个人标定。省略时 MuJoCo 回放默认加载仓库的 `recordings/mapping_guided_02.json`。
- 默认按原时间间隔播放一次。`--replay-loop` 循环播放，`--replay-speed 0.5` 以半速查看。变速也会改变仿真时间间隔，比较轨迹时保留原速。
- `--headless` 适合批量检查。正常结束可见 `Replay teleoperation phase completed.`，汇总 `frames` 应等于输入的 `teleop` 帧数。

### 用录制代替实时输入，离线复现第一视角

以下命令只读文件，不启动头显连接。若使用第 5 步同时录制的轨迹，将 `timed01.npz` 换成 `desk01.npz`。录制时如调整过 `--wrist-scale`、`--follow-wrist position` 或 `--tracking-timeout`，回放时也带上原参数。

```bash
python DHandControl/scripts/visionpro_session.py info \
  --input results/mujoco/user01/timed01.npz

python DHandControl/scripts/mh6_teleop_run.py --mujoco --first-person \
  --replay-session results/mujoco/user01/timed01.npz \
  --mapping-calibration results/mujoco/user01/mapping.json \
  --debug-log results/mujoco/user01/timed01.replay.jsonl
```

未做个人标定时可以暂时去掉 `--mapping-calibration` 和路径，使用仓库示例标定检查手腕和视角。手指动作精度仍应使用个人标定。老 NPZ 已包含腕部位姿，缺少头部字段时会使用固定人眼视角，汇总显示 `fixed_first_person`。包含有效头部数据时显示 `tracked_head`。

<a id="data"></a>

## 8. 读取轨迹数据

| 想看什么 | 看哪个文件或字段 |
| --- | --- |
| 输入手势和时间 | `take01.npz` 中的 `timestamps`、`phases` 和 `transforms`。每帧 27 个 4×4 变换矩阵，时间单位为秒 |
| 原始右腕与头部 | 右腕是 `transforms[:, 0]`。录制头部后可读取 `head_transforms` 和 `head_valid`，按有效掩码筛选，位置单位为米 |
| 整手与视角 | 跟随模式下的 `simulation.wrist_target_m` 和 `simulation.palm_base_m` 分别是腕部目标与仿真基座位置。第一视角另有 `simulation.eye_position_m`、`simulation.eye_quat_wxyz` |
| 控制器九路位置 | `take01.live.jsonl` 中的 `control.positions`，包含 F1～F5、M1～M4，使用执行器位置单位 |
| 21 个目标角与实际仿真角 | `simulation.target_qpos_rad` 和 `simulation.qpos_rad`，单位为弧度，顺序见首帧 `simulation.joint_names` |
| 方块位置与接触 | 接触场景中的 `simulation.object_position_m` 和累计 `simulation.hand_object_contact_samples` |
| 重新计算的结果 | `take01.replay.jsonl`。回放从骨架重新求解，现场的关节运动以 `take01.live.jsonl` 为准 |

<details>
<summary>检查日志并把 21 个关节的实际仿真角导出为 CSV</summary>

在仓库根目录运行。下面读取现场日志，首列为仿真时间（秒），其余列为按关节名排列的角度，单位为弧度。如果只录了骨架，可以改读回放日志。

```bash
python - <<'PY'
import csv
import json
from pathlib import Path

src = Path("results/mujoco/user01/take01.live.jsonl")
dst = src.with_suffix(".csv")
with src.open(encoding="utf-8") as inp, dst.open("x", newline="", encoding="utf-8") as out:
    writer = csv.writer(out)
    count = 0
    for line in inp:
        frame = json.loads(line)
        sim = frame["simulation"]
        if count == 0:
            names = sim["joint_names"]
            assert len(names) == 21
            writer.writerow(["time_s", *names])
        assert len(sim["qpos_rad"]) == len(names)
        writer.writerow([sim["time_s"], *sim["qpos_rad"]])
        count += 1
print(dst, count, "frames")
PY
```

示例使用独占创建，已有同名 CSV 时请换文件名。查看输入骨架请保留 NPZ，CSV 只包含仿真关节角和时间。

</details>

## 9. 常见问题

| 现象 | 处理方法 |
| --- | --- |
| 启动后只有文字，还没出现窗口 | 单独标定不会开窗口。首次直接遥操作要先完成标定。另检查是否使用了 `--headless` |
| `No module named avp_stream` | 先用 `conda activate DHand`，检查 `which python`。若仍缺包，在仓库根目录运行 `python -m pip install -r requirements-dhand.txt`，再按[第 3 步](#track)检查导入 |
| 提示没有显示器 | 用 Ubuntu 桌面终端，或给回放命令加 `--headless` |
| `Tracking lost` | 保持右手可见并检查网络。默认 250 毫秒没有新有效帧后保持上一目标，恢复时显示 `Tracking recovered` |
| 只能看见手指动、整手移动很小 | 使用 `--follow-wrist` 或 `--first-person`，通过 `info` 查看腕部移动范围。原来的握拳录制中手腕只移动了几厘米 |
| 视频没有画面 | 先检查右手追踪和实时 IP，再看 SDK 连接日志及 `callback_frames`。局域网模式下检查电脑与头显能否互访，以及 SDK 的 8888、9999 服务和 WebRTC 媒体连接。详见[回传说明](#avp-video) |
| 标定提示跨度不足或返回自然位失败 | 动作到位后保持，分开做拇指内旋和抬起。回到最初放松姿态，按[第 4 步](#calibrate)处理 |
| `no 'teleop' frames` | 选到了只有标定的 NPZ，改用包含正式动作的 `take01.npz` 或 `full.npz` |
| 手指会动但掌部保持，或接触时角度有差异 | 先查 `palm_held_frames` 和 `palm_hold_reasons`。掌部保护可单独保持 M1～M3。接触模式下关节还会受动力学约束 |

[手动控制、碰撞显示与关节单位](simulation/README.md) · [标定细节](docs/mh6_guided_calibration.md) · [仿真验收](simulation/docs/INTEGRATION.md) · [控制链路](simulation/docs/ARCHITECTURE.md)

---

<details>
<summary>原有实机控制流程（仅做仿真请跳过，展开后含切换分支和驱动实物的命令）</summary>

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

</details>
