# 重定向行走（RDW）仿真大作业

新增 [多人协同 RDW 与三人交会演示](COOPERATIVE.md)，使用 `--controller cooperative` 运行。

在给定物理空间、虚拟环境和虚拟路径的条件下，模拟一名或多名用户走完整条路径。控制器通过平移、旋转和曲率增益改变物理与虚拟运动的对应关系，尽量减少碰到物理边界、场地内障碍或其他用户所触发的重置（Reset）。触发后，按框架支持的方式完成重置并继续原虚拟路径。实验主要比较 Reset 次数，同时检查路径完成率和施加的增益。

- [课程命题与评分原文（RDW仿真.pdf）](RDW仿真.pdf)
- [阶段计划、验收清单与进度（PROGRESS.md）](PROGRESS.md)
- [进阶与探索的基准结果（BENCHMARK.md）](BENCHMARK.md)
- [控制器选择与预测曲率实验](ADVANCED_EXPLORATION.md)
- [课程报告](REPORT.md) · [第三方资料与许可记录](third-party/README.md)
- 本地开发分支为 `rdw-simulation`，基于 `lab3` 创建。小作业 3 的 Unity 工程位于仓库根目录，RDW 仿真独立位于 `rdw_sim/`。

## 运行仿真

在仓库根目录使用 Python 3.10 或更新版本。仿真及测试只用 Python 标准库。

```powershell
python -m rdw_sim rdw_sim/examples/wall.json --controller none --output wall.json
python -m rdw_sim rdw_sim/examples/obstacle.json --controller p2r --output obstacle.json
python -m rdw_sim rdw_sim/examples/two_users.json --controller none --output two_users.json
python -m unittest discover -s rdw_sim/tests -v
```

基础控制器可选 `none`、`s2c`、`s2o`、`p2r`，进阶控制器可选 `arc`、`apf_s2t`。探索曲率平滑时，可分别运行普通指数平滑 `p2r_smooth`、风险门控平滑 `p2r_risk_smooth` 和新版 `p2r_continuous`。去掉 `--output` 时结果写到标准输出。正常走完返回退出码 `0`，超时或受阻返回 `1` 并留下仿真结果，命令或输入错误返回 `2`。

新增的 `p2r_predictive` 在障碍物和多人场地按有限预测时域调整曲率。要比较如何选择已有控制器，可用 `adaptive_probe` 在出发前试走短前缀，`adaptive_context` 加载随代码提供的静态模型，或 `adaptive_online` 在行走中按局部风险切换。三个选择器的 JSON 输出均含 `selection`，可核对选中的方法或在线切换统计。[方法、实测与复现命令](ADVANCED_EXPLORATION.md)

| 示例 | 可检验的行为 |
| --- | --- |
| [`wall.json`](../rdw_sim/examples/wall.json) | 单用户长直线，从靠近墙的位置出发，检查边界 Reset 和恢复行走。 |
| [`obstacle.json`](../rdw_sim/examples/obstacle.json) | 物理场地中有障碍物，虚拟路径包括较长的直线和转角，检查障碍物 Reset 与增益响应。 |
| [`two_users.json`](../rdw_sim/examples/two_users.json) | 两人在不同虚拟路径上行走，初始物理朝向相对，检查同时推进与多人 Reset。 |
| [`arc_alignment.json`](../rdw_sim/examples/arc_alignment.json) | 双封闭场地中障碍位置不同，用于检查 ARC 对齐和论文 Reset。 |
| [`apf_s2t_corridor.json`](../rdw_sim/examples/apf_s2t_corridor.json) | 物理与虚拟布局不同的走廊，用于检查 APF-S2T 的双场地目标选择。 |

输入使用米、弧度和秒。单用户场景沿用 EasyRDW-Web 的 `border_phys`、`border_virt`、`obstacles_phys`、`obstacles_virt`、`initial_user_phys`、`initial_user_virt`、`poi`、`walk_speed` 与 `turn_speed` 字段。多人场景用 `users` 数组给出各用户的初始位姿和路径，环境与速度由场景共享。示例额外设置了仿真步长 `dt` 和物理碰撞圆半径 `user_radius`。

控制器使用物理朝向逆时针为正的二维坐标。平移增益为虚拟距离除以物理距离，旋转增益为虚拟转角除以物理转角，曲率单位为物理弧度／米。`controller_options` 可覆盖增益参数，例如设置 `orbit_radius` 指定 S2O 的目标轨道半径。`max_steps` 限制仿真步数。

结果的 `users` 记录每名用户的 `physical_trajectory`、`virtual_trajectory`、`gains`、`resets` 和 `progress`。顶层 `events` 汇总 Reset 事件，`reason` 为 `boundary`、`obstacle` 或 `user`。`applied: false` 表示该步的增益提案因碰撞被回退。比较时同时检查 `status`、路径完成情况和 Reset 次数；多人交会可能为多名用户各记一次。

## 评分路线

| 评分项目 | 计划 | 提交证据 |
| --- | --- | --- |
| 基础 40 分 | 复现 S2C（Steer-to-Center）及 S2O（Steer-to-Orbit） | 对照原论文核验目标方向和轨迹。在相同场地、初始位姿、路径下比较两者。 |
| 基础 20 分 | 复现一种 APF，优先采用 Thomas 与 Rosenberg 的 P2R | 对照论文核验墙、障碍物和角落附近的引导方向，演示碰撞触发、重置和恢复行走。 |
| 进阶 20 分封顶 | ARC 对齐方法（10 分）加 APF-S2T（2024 年独立论文，课程该档 10–20 分）。 | 提供双封闭场地、走廊示例、论文公式对应关系、参数和仿真适配说明。 |
| 探索 5 分 | 多场景和多路径的基准测试及解释 | 提交实验配置、原始数据、汇总表与轨迹。结合增益和场地结构解释方法在哪些条件下成功或失效。 |
| 探索 10 分 | 自适应控制器选择 | 对比出发前按场景选择和行走中按风险切换。使用未调参的案例比较强固定法、原阈值和新方法的 Reset、逐例结果及计算开销。 |
| 探索候选 15 分 | 优秀新方法或获认可的评价创新 | 连续及预测曲率与原始 P2R、强固定法及消融版本配对。用步行段内和跨模式曲率变化、转向量及 Reset 衡量效果，并列出退化案例。 |

先确保基础与进阶有完整证据，设计目标为 **60 + 20 + 5 + 10 + 最多 15 = 110 分的名义评分覆盖**。课程总成绩封顶 **100 分**，多出的覆盖留作评审余量。基础和进阶均拿满、基准测试和选择也拿满时，还需至少 5 分被认可的其他探索才达到 100。优秀新方法的探索计分涉及进阶成果，需事先请助教确认该评法；若认可，可用新方法走进阶路线，同时保留经典与论文复现证据。表中分数是评分项额度，实际以验收效果和助教判定为准。命题 PDF 标为 2025 年，排期前核对本学期采用的版本、截止时间和提交入口。

## 框架与技术决策

课程 PDF 允许使用其他框架。本项目采用独立的 Python 二维仿真，以便在本地直接运行同一控制器入口，并对单用户和多用户使用统一的碰撞和 Reset 规则。EasyRDW-Local-Stable 当前无法读取。已核对 [EasyRDW-Web 固定版本](https://github.com/MoonstoneF/EasyRDW-Web/tree/10a2641758b7f633a8b2a3480a87d9de83882aad) 的单用户配置及 JavaScript 在线控制器接口，项目参考其场景字段和单位，控制器通过 Python CLI 运行。

S2C、S2O 和 P2R 共用同一个仿真 Reset。仿真按帧扫掠圆盘，通过同步提案检查用户间碰撞。碰撞导致该帧物理和虚拟推进回退，仿真立即调整物理朝向，下一帧尝试沿原虚拟路径继续。同一次接触的连续重试只记一次 Reset，移动脱离后可记录新事件。P2R 论文 §4 的重置策略可以另作整套方法的对照。S2C、S2O 的目标几何及阻尼另外参考课程推荐的 [OpenRDW 固定版本](https://github.com/yaoling1997/OpenRDW/tree/2291fcb918f0136ce60a55d1b3448ec2d603d546)，实现注释记录了二维适配和出处。当前 S2C、S2O 采用无状态控制，省去了原参考实现中跨帧平滑及临时目标跟踪。

- [EasyRDW-Local-Stable](https://github.com/AlyName/EasyRDW-Local-Stable)
- [EasyRDW-Web](https://github.com/MoonstoneF/EasyRDW-Web)
- [Awesome-RDW](https://github.com/yaoling1997/Awesome-RDW) · [RDWT](https://github.com/USC-ICT-MxR/RDWT) · [OpenRDW](https://github.com/yaoling1997/OpenRDW) · [OpenRDW2](https://github.com/omegafantasy/OpenRDW2)

## 进阶复现

| 方法 | 复现内容 | 仿真适配 |
| --- | --- | --- |
| ARC | 物理、虚拟两场地各取正前、左、右距离，以三项绝对差之和衡量对齐；根据前后帧趋势调整旋转；Reset 按 20 个候选朝向匹配虚拟前向距离。 | 从论文和 [作者代码固定版本](https://github.com/pasumi/pasumi/tree/4f41dbed758985b7541f35aa5e94499cd89beb30) 核对比例，在项目的虚拟／物理增益定义下取倒数。曲率上限采用作者代码所对应的 7.5 米半径，Reset 后清理该用户的误差历史。 |
| APF-S2T | 在对齐后的物理与虚拟可行区域中选代价最低的样点；根据物理与虚拟的目标方向和目标距离设置增益。 | 复现 0.1 米网格和射线 APF，射线数设为 72，论文未给射线数。物虚安全距离按真实障碍的整段扫掠检查，报告明确列出无候选和固定虚拟步长的处理。 |

OPG-RDW 也做了规模核算。以论文 0.5 米位置网格、每处 12 个朝向估计，20 米见方场地在排除边界前约有 2 万个位姿和 4.07 亿个有向位姿对。本轮据此采用计划中的备选 APF-S2T，在现有 Python 接口上完成第二篇复现。

两个示例都可用公共 Reset，也可用 `--native-reset` 尝试论文朝向。仿真器会用被拒那一步的运动长度和曲率检查该朝向；提案不可行或尝试后仍然卡住时回退到公共 Reset。论文没有给出多用户行为的部分以公共机制接管。复现证据是算法单测和本项目场景结果，未逐数复制原论文实验表。

## 基准与探索

```powershell
python -m rdw_sim.benchmark --methods none s2c s2o p2r arc apf_s2t p2r_smooth p2r_risk_smooth --output rdw_results
python -m rdw_sim.benchmark --quick --output rdw_quick
python -m rdw_sim.benchmark --quick --methods arc apf_s2t --native-reset --output rdw_native
python -m rdw_sim rdw_sim/examples/two_users.json --controller adaptive --selector-model rdw_results/selector_model.json
python -m rdw_sim.trajectory_plot rdw_results/configs/test_skew_long.json rdw_results/raw/test_skew_long__arc.json trajectory.svg
```

完整基准包含 6 个开发场景和 8 个留出场景。每个场景用相同配置分别运行所有候选，公平对照统一公共 Reset 和实际输出的增益边界。原生 Reset 另跑。输出包括 `manifest.json`、`raw/`、`metrics.csv`、`summary.csv`、`paired.csv`、`ablation.json`、`REPORT.md` 及冻结的 `selector_model.json`。空输出目录用于单次运行；重新运行用新目录。无有效路程的每百米指标留空，未完成病例保留完成状态和已走距离。

选择器在每条路径开始前选一次控制器。它只用 6 个开发场景的已知表现，按场地与路径特征找最接近的开发场景，再在 8 个独立留出场景上与开发集最强固定控制器及简单规则比较。选择理由、训练案例和选择分布均可追溯。

风险感知平滑在低风险时对 P2R 的增益做指数平滑，前方圆盘净空或与其他用户的净距较小时加大新值权重，以缩短转向响应延迟。原版 P2R、固定指数平滑和风险感知平滑构成消融。预先固定的评价是保持完成率、减少曲率变化率、留出组平均每例额外 Reset 不能超过一次。增益变化率仅度量仿真中的平滑性。相关工作讨论了位置或导数平滑带来的延迟，以及用势场感知其他用户，本项目的门控作用于控制输出，无需预测用户轨迹。[Hirt 等，2024](https://doi.org/10.3389/frvir.2024.1259429) · [Dong 等，2020](https://doi.org/10.1109/VR46266.2020.00033)

`p2r_continuous` 保留 P2R 的平移、原地转向及最大步行曲率。势场目标在身体正前或正后 15° 附近摆动时，保持上一次选择的转向侧；目标离开这个范围后可以换向。正常步行时按时间和实际物理步长逐渐逼近新曲率，单步变化不超过 `min(0.4 × dt, 0.4 × 物理步长)`，对应的速率单位分别为 rad/(m·s) 和 rad/m²。每次开始步行或从 Reset 恢复时重新以当前 P2R 指令初始化。实现中的注释记录了连续曲率的论文出处，以及本项目自行选择的参数。[算法实现](../rdw_sim/continuous_curvature.py) · [平滑算法复核](BENCHMARK.md#平滑算法复核)

## 论文与代码出处

| 方法 | 首读来源 |
| --- | --- |
| S2C、S2O | Hodgson 与 Bachmann（2013），[Comparing Four Approaches to Generalized Redirected Walking: Simulation and Live User Data](https://ieeexplore.ieee.org/document/6479192/) |
| P2R（APF） | Thomas 与 Rosenberg（2019），[A General Reactive Algorithm for Redirected Walking Using Artificial Potential Functions](https://doi.org/10.1109/VR.2019.8797983) |
| ARC | Williams、Bera 与 Manocha（2021），[ARC: Alignment-based Redirection Controller for Redirected Walking in Complex Environments](https://arxiv.org/abs/2101.04912) |
| OPG-RDW | Xu 等（2022），[Optimal Pose Guided Redirected Walking with Pose Score Precomputation](https://doi.org/10.1109/VR51125.2022.00086) |
| APF-S2T | Chen 等（2024），[APF-S2T: Steering to Target Redirection Walking Based on Artificial Potential Fields](https://doi.org/10.1109/TVCG.2024.3372052) |
| 自适应选择相关工作 | [Adaptive Redirection: A Context-Aware Redirected Walking Meta-Strategy](https://doi.org/10.1109/TVCG.2022.3150500) |

凡参考论文的实现，在相关函数或类旁以**代码注释**注明作者、年份、论文题名或 DOI、对应章节、公式或算法号，以及坐标系、边界、增益或 Reset 等适配差异。借鉴现有代码时进一步注明原仓库、固定提交、文件路径和许可证，按许可保留相关署名和声明。若框架已提供某个基线，标明框架提供部分与小组复现、改动和验证的部分。

## 最终交付

提交报告、可执行的全量源码及运行说明、展示 PPT，以及用于复现结论的实验配置、测试案例和数据。报告说明每项评分对应的控制器、实验或创新，并给出主要图表和不足。效果对照、复跑要求和文件核对见[进度清单](PROGRESS.md)。
