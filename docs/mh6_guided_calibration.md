# 分阶段标定与简短语音提示

首次在 MuJoCo 中操作，请从[启动准备](../README.md#prepare)和[首次标定](../README.md#calibrate)开始。下文说明分阶段采样的细节和失败恢复。

当前实时标定默认使用 `staged_v4`。程序将拇指掌面内旋和 M4 出掌面偏转分开采集，各做两次。开始的自然位同时确定两个零参考。内旋只更新旋转端点，抬起只更新偏转端点，允许另一分量伴随少量变化。程序按顺序播放仓库 `DHandControl/assets/calibration_voice/` 中的 9 条提示，缺少可选的 `thumb_abduct.wav` 时会显示文字。

## 直接使用

在仓库根目录运行 `conda activate DHand`，再执行下面的命令，替换示例头显地址。此命令只采集人手标定。

```bash
python DHandControl/scripts/visionpro_session.py record \
  --avp-ip 192.168.8.141 --mode calibration --rate 30 \
  --output results/mujoco/user01/calibration.npz \
  --mapping-output results/mujoco/user01/mapping.json
```

成功后，`calibration.npz` 保留稳定片段、动作过渡和重试片段。`mapping.json` 保存人手参数，`mapping.report.json` 保存质量报告。不指定 `--mapping-output` 时只保存 NPZ。可按[首页第 4 步](../README.md#calibrate)重新导出。

独立录制和导出命令默认拒绝同名文件。遥操作入口的 `--record-session` 和 `--debug-log` 请使用新路径。需要在标定后直接进入仿真时，见[实时控制](../README.md#live)。如果只测试求解器，可在新目录下运行以下命令。

```bash
python DHandControl/scripts/mh6_teleop_run.py \
  --solver-only --avp-ip 192.168.8.141 \
  --save-mapping-calibration results/solver_only/user01/mapping.json \
  --record-session results/solver_only/user01/full.npz \
  --debug-log results/solver_only/user01/solver.jsonl
```

按 Ctrl+C 结束正式动作测试。标定成功后先保存原始标定检查点，再播放“标定完成”；
最终退出时原子更新 NPZ，加入正式动作。`--mode full` 的独立录制也采用相同检查点机制。

## 操作员流程

每个动作做到位后保持，听到“自然张开”再放松。自然位不要过度伸直。

| 阶段 | 次数 | 使用的数据 |
|---|---:|---|
| 自然放松 | 1 | 五指弯曲、拇指旋转、M4 出掌面角、四组指尖距离的中位数零参考 |
| 缓慢握拳 | 2 | 只更新五指弯曲的向内端点 |
| 拇指沿掌面向内旋转，尽量少抬起 | 2 | 只更新 Solver 所用的拇指旋转端点 `thumb_rotation_closed` |
| 拇指抬离掌面，尽量少沿掌面旋转 | 2 | 只更新 M4 出掌面角端点 `thumb_abduction_endpoint_deg`，允许相对自然位正反两个角度方向 |
| 拇指与食指、中指、无名指、小指依次对指 | 每组 1 | 各自只更新对应指尖距离端点 |
| 回到自然位 | 1 | 检查 h/v/r、各指弯曲、拇指内旋和 M4 是否回到起始姿态，保留原零点 |

每条语音同步播放完成后，默认留 3 秒动作时间，再采稳定片段 1.5 秒；自然位采样
默认 3 秒。动作之间播放自然位提示，再留 2 秒放松。全流程约 2 分钟，含播放时长；
失败重试会延长时间。可用 `--calibration-move-seconds`、`--calibration-hold-seconds`、
`--calibrate-seconds` 调整，稳定窗口必须允许至少 5 帧。

端点取稳定窗口的中位数；两次握拳、旋转、偏转的端点取两次中位数的中位数。
只有该阶段所有相关特征通过检查才更新参数。四组对指不会使用握拳阶段的距离，
各阶段也不会互相覆盖端点。

## 质量检查及记录

最低向内跨度为五指弯曲 0.08 rad、拇指旋转 0.06 rad、M4 偏转绝对跨度 0.06 rad、对指距离 5 mm，同时必须
超过自然位及端点稳定窗口的 3 倍稳健噪声估计（1.4826 × MAD）。还检查窗口的
95–5 百分位跨度和重复端点一致性。最终自然位的 h、v、r 中位数均须不超过 0.15。
程序还会在截断之前逐项检查五指弯曲、拇指内旋与已标定的 M4。每项计算
`median(abs(当前值 - 自然值)) / abs(端点值 - 自然值)`，大于 0.15 或非有限值会导致验证失败。
`verification.failed_components` 列出超限项。M4 标定也拒绝退化掌坐标系和零长度拇指根部骨段。
这些是人手采样质量的初始测试阈值，可按真实录制分析调整，与机器人限位无关。

范围不足、采样不足或保持不稳定会打印具体原因，并只自动重试当前阶段一次。
再次失败则停止标定，不沿用默认端点、不播放完成。中断或失败时已采数据仍保存到
NPZ；不完整的分阶段录制不能导出为有效标定文件。

返回自然位也会单独重试一次。失败时可检查超限分量和阈值，报告保留每次
验证的数值和窗口下标。不会因为最后一步失败而重新采集通过的握拳、旋转和对指。

如果所有动作阶段已通过、仅最终自然位未通过，可以从原始录制补做这一步：

```bash
python DHandControl/scripts/visionpro_session.py record \
  --avp-ip 192.168.8.141 --mode calibration --rate 30 \
  --resume-calibration results/mujoco/user01/calibration.npz \
  --output results/mujoco/user01/calibration_retry.npz \
  --mapping-output results/mujoco/user01/mapping.json \
  --calibration-move-seconds 4
```

只需恢复与开始标定时一致的自然姿态，尤其让拇指放松，不必再握拳或对指。
原 NPZ 不会覆盖，新录制保留原始帧和端点，并追加自然位验证；记录恢复来源及其
SHA-256。动作阶段不完整的文件不能用此方式恢复。只有新验证通过才生成正式
Mapping JSON，不放宽 0.15 门限，也不自动修改自然位零点。

首次真实录制 `calibration_guided_01.npz` 共 1800 帧，握拳和旋转重试后均通过，
四组对指也通过。失败的最终中位数为 h=0.02586、v=0.00259、r=0.16134；
仅 r 超过 0.15。末尾拇指旋转代理角比起始高约 7.65°，各窗口本身波动较小。
骨架记录不能单独区分操作姿态变化与追踪估计差异。原数据仍标记为未完成，尚未
强制生成标定文件，诊断见 `artifacts/calibration_guided_01/diagnosis.json`。

本次验证只检查返回自然位；还没有自动完成一次独立的握拳、旋转及四组对指复测。
自然位噪声会保存，目前没有自动新增控制死区。

新 Mapping JSON 为 format_version=2，包含 `thumb_abduction_neutral_deg` 与
`thumb_abduction_endpoint_deg` 两个人手角度。每次新标定重新采集，不写入硬件配置。
硬件配置只保存电机启动位、限位、位置阈值和电机映射端点。

NPZ 保留原容器格式，当前阶段标签包括：`grasp`、`thumb_rotate`、`thumb_abduct`、`opp_index`、
`opp_middle`、`opp_ring`、`opp_little`、`transition`、`verify_neutral`。
`metadata.calibration_protocol=staged_v4`；`calibration_segments` 以帧下标明确标记
各次稳定窗口及是否被接受。离线导出只采用被接受的窗口，并重新检查质量。

## 播放与兼容性

Linux 默认使用 `paplay`，没有该命令时使用 `aplay`；macOS 可使用 `afplay`。
缺少播放器或播放失败会提示并转为文字引导。可以用
`--no-calibration-voice` 显式静音，或用 `--calibration-voice-dir PATH` 指定包含同名
WAV 提示文件的目录（仓库自带 9 条）。Ctrl+C 会终止正在播放的提示并进入保存退出流程。

M4 录音已接入：用户原始文件保存为 `thumb_abduct.m4a`，播放文件为单声道 24 kHz、16 位 PCM 的 `thumb_abduct.wav`。
原始文件与播放文件的校验值、时长保存在 `manifest.json`；运行时不依赖微信目录或 FFmpeg。
兼容旧语音目录：没有该文件不阻止标定，不会占用错误动作的旧录音。

所有离线回放和固定 JSON 标定运行都不初始化播放器，不播放语音、不等待语音计时。
旧 `staged_v2` 按其独立 `thumb_abduct` 阶段重建；旧 `staged_v3` 继续在 `thumb_rotate` 的相同窗口中重建两项端点。
新 `staged_v4` 则严格要求两个独立阶段均完成，不能用旧旋转窗口补齐缺失的 M4 阶段。
旧 Mapping JSON 仍可使用，但不会自动获得独立动作的端点，采用新流程需要重新录制标定。
旧 `staged_v1` 原样重建和恢复，不凭旧动作猜测 M4 端点；旧 format_version=1 Mapping
仍可加载，仅 M4 保持未标定状态。旧 `neutral/range/teleop` 录制自动沿用历史标定算法；需要新录制也使用旧流程时，
显式指定 `--calibration-flow legacy`。`--range-calibrate-seconds` 仅作用于旧流程。

现有 `mapping_01.json`、录制文件、抓持权重、Solver 源码、原生工作空间零输入和
硬件输出锁均未修改。分阶段标定产生的人手三分量仍按 `(u1,u2,u3)=(h,r,v)` 输入
`closing_only` 条件工作空间，再调用原闭环角度求解器；见 [向内工作空间](mh6_inward_workspace.md)。
