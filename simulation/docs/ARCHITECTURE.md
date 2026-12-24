# 遥操作与 MuJoCo

## 运行边界

本仓库根目录下的 `simulation/` 是运行副本，包含模型、网格、配置和 `src/dhand_sim/`。运行时不读原 `Simulation-mujoco/`、归档、外部工作树或 MATLAB。根目录的 `DHandControl/scripts/mh6_teleop_run.py` 负责输入、标定、滤波、解算、九路保护和日志。仿真入口固定传入 `--mujoco`，普通控制器在未选择仿真时无需导入 MuJoCo。

```text
AVP 新帧 / NPZ 时间戳
  → MH6HandMapper → CommandLowPassFilter → PalmSolverAdapter
  → NineChannelPreview → ActuatorIO(sender=None)
  → MuJoCoHand → TeleopBridge
      ├─ 姿态模式  qpos、关节弧度目标、mj_forward
      └─ 接触模式  机构角目标、mj_step、自由方块
```

`mh6_mujoco.py` 检查执行状态和真机标记。`teleop_bridge.py` 只使用通过九路控制器位置限制的预览。接触场景让 `InteractionWorld` 直接持有同一个已验证的 `TeleopBridge` 状态。手动交互使用普通的 `CommandState`，同样检查 `closing_only` 和固定分支。

## 九路目标和模型单位

| 通道 | 对应变量 | 换算 |
| --- | --- | --- |
| F1 | 拇指弯曲 | 按配置的开闭端点计算行程比例，再沿拇指机构曲线反求角度 |
| F2～F4 | 食指、中指、无名指 | 按通用长指曲线分别反求，各自执行位置步长保护 |
| F5 | 小指 | 按短指曲线反求 |
| M1、M2、M3 | arpha3、arpha2、arpha1 | 使用已接受的条件工作空间坐标和 plus_acos 根，核对三个浮点电机值及整数目标 |
| M4 | 拇指根部偏转 | 人手出掌面信号经控制器得到位置，再将配置的中位至端点映射至 −25° 至 −133.5° |

掌部使用控制器的 `workspace_input` 直接重建机构姿态。将近乎为零的侧向角再做一次逆解，会在平掌双根附近误拒有效输入。校验仍包括三路电机、原始求解器的角度顺序和整组跳变保护。当控制器拒绝某一掌部请求时，保持六个掌部关节与三路掌部指令，其他通道继续更新。数值零处理只在 arpha2 不超过 0.000001° 时使用准确平掌。

模型使用原有的六轴内折方向、单轴限位、闭环 weld 和手指耦合。仿真输入角和模型关节角的参考零点见 `config/kinematics_reference.json`。运动学模式向 MJCF 的原生位置执行器写关节弧度。接触模型经仿射传动接收机构角度，接受新目标前按上一条目标推进到当前采样时刻。无窗口回放不等待墙钟，仍保留录制间隔。物理步长为 0.5 ms，余量跨帧保留。

## 校验范围

仿真端点、碰撞代理、质量、阻尼、摩擦和驱动参数未做真机标定。接触模式默认关闭手部自碰撞。当前实现没有向控制器回送实测力或真机状态，接触计数和模拟法向力仅用于场景检查。实际 AVP 的端到端时延、失联恢复和实物位置精度仍需设备验证。
