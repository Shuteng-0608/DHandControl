# Branching

> 此页保存原工程的分支历史。本副本位于 DHandControl 的 `simulation/`，与控制器同属一个仓库。使用当前仓库的 `git status` 确认本机分支，不需要新建工作树。运行说明见[仿真入口](../README.md)。

## 当前状态

2026-12-23执行`git fetch --all --tags`，获取原仓库全部远程分支和标签。远程为`https://github.com/Shuteng-0608/DHandControl.git`，当前有13条远程分支记录；分支对象已在本地，不需要复制成13个工作目录。

从原工作分支visionpro-mujoco的当前提交386d700创建并切换到`sim/main`。master和visionpro-mujoco保留原指针，没有合并远程功能分支；没有提交或推送。本地既有未提交实机修改仍在工作区，分支创建不会自动保存或隔离这些改动。

## 建议约定

| 分支 | 用途 |
| --- | --- |
| `master` | 保留原仓库基线，按原项目约定维护 |
| `sim/main` | 本项目仿真的集成与稳定工作线 |
| `sim/collision` | 碰撞体、接触设置等单项任务 |
| `sim/object-interaction` | 物体场景及交互任务 |
| `sim/ros2-bridge` | 仿真通信接口任务 |

后三条是命名示例，本次没有提前创建空分支。一个具体任务对应一个短期分支，完成并检查后合并回sim/main；不按每个手指、模型文件或程序模块建立永久分支。模块通过simulation内部目录分开。

## 提交范围

当前仿真目录尚未提交。准备保存时只选择仿真工程和本次更新的入口说明，不使用`git add .`混入既有实机改动：

```bash
git add Simulation-mujoco/simulation DHandControl/README.md
git diff --cached --name-only
git diff --cached
```

确认暂存范围后再提交；建立分支本身不是代码备份。后续任务从已经保存的sim/main开始，例如：

```bash
git switch sim/main
git switch -c sim/collision
```

切换其他开发线前先确认工作区状态；未提交修改不会因目录不同而自动归属某条分支。

需要同时查看原仓库另一分支时，可在另外的临时工作目录使用worktree，不覆盖当前仿真工作区，例如：

```bash
git worktree add --detach ../DHhand-review origin/codex/teleop-v204-contact-hold
```

不在DHandControl或simulation中再次执行git init，不建立嵌套仓库。

## 本次获取的远程分支

以下为本次获取时的版本快照，未据分支名断言其功能已经验证，也未将它们合并进仿真。

| 远程分支 | 提交 |
| --- | --- |
| `origin/codex/finger-contact-guard` | `b3a99d8` |
| `origin/codex/palm-fallback-control` | `e44077a` |
| `origin/codex/palm-neutral-to-grasp` | `91ce145` |
| `origin/codex/signed-palm-mapping` | `732aace` |
| `origin/codex/teleop-atomic-ack` | `5f94bcd` |
| `origin/codex/teleop-atomic-oneway` | `4c18cec` |
| `origin/codex/teleop-v204-contact-hold` | `a4bbf69` |
| `origin/codex/thumb-participation-intent` | `001d0f7` |
| `origin/feature/codex-modbus-refactor` | `b5ae2db` |
| `origin/feature/teleop-fast-path` | `168d5d3` |
| `origin/feature/teleop-fast-path-v204` | `f682081` |
| `origin/main-udp` | `53ebce3` |
| `origin/master` | `386d700` |
