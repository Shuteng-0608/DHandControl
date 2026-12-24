# Provenance

> 当前运行副本来自 `~/Simulation-mujoco/simulation`，所有运行资源位于仓库内。以下为移植前记录，当前入口及数值检查见[移植验收](INTEGRATION.md)。

## 当前修订

2026-12-24版本0.2.0：从oneway 4c18cec6e0be移植closing_only至 `kinematics/inward.py`；收窄掌部单轴包络并固定解析plus分支。新增数值平掌处理和角度输入成员检查；原MATLAB、外部控制求解器、oneway副本及手指公式未改。下文复制哈希为迁移历史，不是当前校验结果。

2026-12-23 按用户转达的设计确认，运行与归档 MJCF/URDF 的六条掌轴统一取反，参考 JSON 增补掌轴版本及原 MATLAB 六角方向约定。下文迁移核对及哈希是修改前历史基线；当前文件哈希见归档关键表格15。此次原生控制与 MATLAB 源码、网格、指关节和输入范围未修改。

## 迁移基线

日期：2026-12-23；工程初始版本0.1.0。

模型、默认角度、参考配置和手指公式取自同仓库的`Simulation-mujoco/最终仿真资料`，掌部求解器取自原项目的`控制解算/10_8_v3/solve_from_arpha2_arpha3_theta1.py`。这些路径只用于说明来源，不是新工程运行依赖。

本次逐字节复制MJCF、URDF、21网格、默认角度、参考配置和两份运动学源码；将控制计算与查看器拆分，7个计算/映射函数的语法树保持一致。原归档、实机代码及项目外原求解文件保持原样；仅更新DHandControl入口README并新增simulation目录。

## 数值迁移核对

- 默认角度模式：101组已核对姿态，新旧21关节数组最大差0 rad，世界位置/朝向最大元素差0。
- 工作空间模式：1003输入，新旧均接受709组、拒绝294组，关节数组一致。
- 484个既有文件哈希未变；21个OBJ通过Git忽略规则检查。
- 这些结果验证重构行为与迁移来源一致，不重新证明实物参数、接触动力学或完整MATLAB默认逆解一致。

## 独立运行与打包

- 标准库unittest共7项通过，覆盖默认姿态、25°输入、拇指参考、两模式回转、闭环/限位、非法输入及跨工作目录入口。
- 工程单独复制到`/tmp`后从其他工作目录运行通过，不读取原归档或项目外求解目录。
- 已在临时目录构建wheel，并在临时Python环境安装；`dhand-sim --headless`与工作空间模式均通过。资源从安装环境的share/dhand_sim读取，实时输入在指定的临时用户配置目录创建。
- 当前DHand环境未安装本工程包或改动依赖；wheel、临时环境和构建产物均留在/tmp，未加入源码目录。
- 原仓库13条远程分支已获取，本地工作分支为sim/main；本次未执行git add、commit或push，归档完整保留。

## 来源文件快照

以下为本次迁移时的内容哈希。后续开发若修改文件，应更新版本与记录；此表不声称始终自动反映未来版本。来源中归档路径相对DHhand，工程路径相对simulation。

| 工程文件 | 来源 | SHA-256 |
| --- | --- | --- |
| `models/metamorphic_hand/coupled_hand.xml` | `Simulation-mujoco/最终仿真资料/仿真模型/coupled_hand.xml` | `91b3caa2224adb00099f5cc818e5c3392490e8a5419d4976e6db659942f98b2b` |
| `models/metamorphic_hand/coupled_hand.urdf` | `Simulation-mujoco/最终仿真资料/仿真模型/coupled_hand.urdf` | `b47a976928a5f3dfe3b9af47e35a38cd40807b41c4e70672887f6924f1c29ffe` |
| `models/metamorphic_hand/meshes/ind_link1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/ind_link1.obj` | `0c728ccb6266cc0af0469f2965c147e6c2140aa3555602657f8b6d3f6fd5149d` |
| `models/metamorphic_hand/meshes/ind_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/ind_link2.obj` | `470956371f0d5c74a8a9b5bfb83ade446609a2174c29ce38846ea57c97f7b384` |
| `models/metamorphic_hand/meshes/ind_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/ind_link3.obj` | `47237b5061348c2e420c7d831ed548d968979970ec933cbd260eb35880a16d79` |
| `models/metamorphic_hand/meshes/lit_link1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/lit_link1.obj` | `63e949769e3427cc401fc6995bc34061d699717125c2b636f21d0ce670aca3bf` |
| `models/metamorphic_hand/meshes/lit_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/lit_link2.obj` | `73581a184c7a4776212c628a1e1b6ffb276f73245b7a992aaf8dbf338de09261` |
| `models/metamorphic_hand/meshes/lit_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/lit_link3.obj` | `c139d95064c5c53844342113fb2ff3cbf953d2ee9a930fc18ed1cb6e8ccc1dbf` |
| `models/metamorphic_hand/meshes/mid_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/mid_link2.obj` | `700cc1780b7b1abf95b3d185503e11a2eb130b8bf76d7496da500dd3dc872b5d` |
| `models/metamorphic_hand/meshes/mid_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/mid_link3.obj` | `4c547f74f8e1fb5dc0fea02da29c1a151a1f8c654db4c0ae17c1d2490b53aa5e` |
| `models/metamorphic_hand/meshes/mid_llink1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/mid_llink1.obj` | `5120a09327ffbdb479fa8b3a2eba89d8dbea0979c84b11144f477b6531360eec` |
| `models/metamorphic_hand/meshes/palm_base.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_base.obj` | `513c7b1ba726fb4ddd04374c802e45707d24e4da336a1c919608b2efaaf94100` |
| `models/metamorphic_hand/meshes/palm_link1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_link1.obj` | `7518c5a4cea2fd10fe42f12ec11e1bb251570065dc6120e6025a664d81895a07` |
| `models/metamorphic_hand/meshes/palm_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_link2.obj` | `5c4472c90219003369cb73a6a3372c2e6cfe93f5ab46692dca6a4aeafa32434d` |
| `models/metamorphic_hand/meshes/palm_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_link3.obj` | `998d8f07fd3240af7f3d37674b7317c7a5607f3c113f2871d93696dee53b48f8` |
| `models/metamorphic_hand/meshes/palm_link4.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_link4.obj` | `f31c852f7c3d4a35e04ac8640c93d33788ff42b8c8bbe79bd9ca3f096ea72ca8` |
| `models/metamorphic_hand/meshes/palm_link5.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/palm_link5.obj` | `dba998670eeeb24076794920027977197b4f977d8db5a50a6f3a95b3a4918dc6` |
| `models/metamorphic_hand/meshes/rin_link1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/rin_link1.obj` | `78df5711887c43e9c9755b1a73a26dc5636e03a7dd6ef0a4ca075951eb66b57f` |
| `models/metamorphic_hand/meshes/rin_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/rin_link2.obj` | `2d66b1b45c6d9dbd0e03469681fa8f1fac40ed968cdfe1883930cbd635ff90c4` |
| `models/metamorphic_hand/meshes/rin_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/rin_link3.obj` | `d6795e5d80b94fdedaa52f238dea195f82ccf451ef178f5e9454fdb2582dfc58` |
| `models/metamorphic_hand/meshes/thu_link1.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/thu_link1.obj` | `49952d9755b7032b88c8c445034c8ac751ffdd82d4d2e3be7c1faacd6c92e88b` |
| `models/metamorphic_hand/meshes/thu_link2.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/thu_link2.obj` | `a463e266a664b74cc746ba6160e49e1262a7bac1cdc4bc69d71fedacf3512756` |
| `models/metamorphic_hand/meshes/thu_link3.obj` | `Simulation-mujoco/最终仿真资料/仿真模型/meshes/thu_link3.obj` | `385b523ce83ac8191c0fda758591e8880ffdf303a315522b351ccd1e560a680e` |
| `config/active_angles.json` | `Simulation-mujoco/最终仿真资料/仿真模型/active_angles.json` | `e808a49468d8e72b4008cd35fe8e2e2b152fc1b75c3a51fdc519eccce4048d69` |
| `config/kinematics_reference.json` | `Simulation-mujoco/最终仿真资料/仿真模型/kinematics_reference.json` | `89375c8733bd14630e6692fc247428299b54b4c338cd2173b913f9cafd9db03b` |
| `src/dhand_sim/kinematics/finger.py` | `Simulation-mujoco/最终仿真资料/运行/hand_kinematics.py` | `8c8ce953ffe59a1691b207a5c430b3f10e78fd5314298af39c71a73b01d7251f` |
| `src/dhand_sim/kinematics/palm.py` | `../控制解算/10_8_v3/solve_from_arpha2_arpha3_theta1.py` | `6dd5c2642cfc4dc7470b75f64cdd74ed51d54a167a03bccf4230e6edc6abcf62` |
