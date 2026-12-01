# 重定向行走（RDW）仿真大作业

在给定物理空间、虚拟环境和虚拟路径的条件下，模拟一名或多名用户走完整条路径。控制器通过平移、旋转和曲率增益改变物理与虚拟运动的对应关系，尽量减少碰到物理边界、场地内障碍或其他用户所触发的重置（Reset）。触发后，按框架支持的方式完成重置并继续原虚拟路径。实验主要比较 Reset 次数，同时检查路径完成率和施加的增益。

- [课程命题与评分原文（RDW仿真.pdf）](RDW仿真.pdf)
- [阶段计划、验收清单与进度（PROGRESS.md）](PROGRESS.md)
- 本地开发分支为 `rdw-simulation`，基于 `lab3` 创建。现有根目录是小作业 3 的 Unity 工程，RDW 仿真的框架、目录和运行入口在跑通示例后确定。

## 评分路线

| 评分项目 | 计划 | 提交证据 |
| --- | --- | --- |
| 基础 40 分 | 复现 S2C（Steer-to-Center）及 S2O（Steer-to-Orbit） | 对照原论文核验目标方向和轨迹。在相同场地、初始位姿、路径下比较两者。 |
| 基础 20 分 | 复现一种 APF，优先采用 Thomas 与 Rosenberg 的 P2R | 对照论文核验墙、障碍物和角落附近的引导方向，演示碰撞触发、重置和恢复行走。 |
| 进阶 20 分封顶 | ARC 对齐方法（10 分）加一篇独立的 2020 年及之后论文复现（10–20 分）。首选 OPG-RDW（2022），备选 APF-S2T。 | ARC 提供有限封闭物理与虚拟空间的对齐实验。第二篇提供方法对应表、参数、复现用例及框架适配说明。优先选原论文可读、框架支持且能闭环验证的方案。 |
| 探索 5 分 | 多场景和多路径的基准测试及解释 | 提交实验配置、原始数据、汇总表与轨迹。结合增益和场地结构解释方法在哪些条件下成功或失效。 |
| 探索 10 分 | 自适应控制器选择 | 根据可获得的场地与路径特征选择已实现的控制器。在未调参的案例上与固定控制器及简单选择规则比较。 |
| 探索候选 15 分 | 优秀新方法或获认可的评价创新。优先考察高风险时放宽平滑约束的 APF 增益控制。 | 提交与原版 APF、普通平滑及最强相关基线的对照和消融。若效果集中在特定场景，解释适用条件并公开其他场景结果。 |

先确保基础与进阶有完整证据，设计目标为 **60 + 20 + 5 + 10 + 最多 15 = 110 分的名义评分覆盖**。课程总成绩封顶 **100 分**，多出的覆盖留作评审余量。基础和进阶均拿满、基准测试和选择也拿满时，还需至少 5 分被认可的其他探索才达到 100。优秀新方法的探索计分涉及进阶成果，需事先请助教确认该评法；若认可，可用新方法走进阶路线，同时保留经典与论文复现证据。表中分数是评分项额度，实际以验收效果和助教判定为准。命题 PDF 标为 2025 年，排期前核对本学期采用的版本、截止时间和提交入口。

## 框架与技术决策

对课程给的本地端和 Web 端各做最小可行性检查，优先采用能稳定复现示例、实现课程统一接口并运行批量实验的一端。记录框架提交号、依赖、启动命令和示例输入，核对物理与虚拟位姿、朝向、距离查询、行走步长、碰撞与 Reset 钩子、随机种子和数据导出。若候选框架缺少 OPG-RDW 所需的位姿可达性或预计算接口，先试小地图验证改动规模，再决定采用 OPG-RDW 或备选论文。

- [EasyRDW-Local-Stable](https://github.com/AlyName/EasyRDW-Local-Stable)
- [EasyRDW-Web](https://github.com/MoonstoneF/EasyRDW-Web)
- [Awesome-RDW](https://github.com/yaoling1997/Awesome-RDW) · [RDWT](https://github.com/USC-ICT-MxR/RDWT) · [OpenRDW](https://github.com/yaoling1997/OpenRDW) · [OpenRDW2](https://github.com/omegafantasy/OpenRDW2)

选择器优先从**每条路径开始前选定控制器**做起，用可行走面积、场地长宽比、障碍密度、物理与虚拟空间几何差异等框架可提供的特征。在开发集依据各控制器表现确定规则，对留出场地和路径冻结规则，再和开发集选出的最强固定控制器比较。若验证表明场内切换有额外价值，再评估驻留时间、迟滞和增益连续性。

新方法的候选问题是：在墙角、狭窄通道或障碍密集场景中，能否在接近碰撞时及时转向，同时减少低风险区间的增益抖动？先查增益平滑和风险自适应的已有方法，再用基准日志确认问题出现，随后锁定一个目标场景族及验收指标。分别报告 Reset、路径完成率和各类增益变化率。变化率是仿真中的平滑性指标，人类舒适度需要额外实验才能判断。若证据不足，以课程认可的其他探索项目补覆盖，并在报告如实说明本方案结果。

## 论文与代码出处

| 方法 | 首读来源 |
| --- | --- |
| S2C、S2O | Hodgson 与 Bachmann（2013），[Comparing Four Approaches to Generalized Redirected Walking: Simulation and Live User Data](https://ieeexplore.ieee.org/document/6479192/) |
| P2R（APF） | Thomas 与 Rosenberg（2019），[A General Reactive Algorithm for Redirected Walking Using Artificial Potential Functions](https://doi.org/10.1109/VR.2019.8797983) |
| ARC | Williams、Bera 与 Manocha（2021），[ARC: Alignment-based Redirection Controller for Redirected Walking in Complex Environments](https://arxiv.org/abs/2101.04912) |
| OPG-RDW | Xu 等（2022），[Optimal Pose Guided Redirected Walking with Pose Score Precomputation](https://doi.org/10.1109/VR51125.2022.00086) |
| APF-S2T（备选） | [APF-S2T: Steering to Target Redirection Walking Based on Artificial Potential Fields](https://pubmed.ncbi.nlm.nih.gov/38437126/) |
| 自适应选择相关工作 | [Adaptive Redirection: A Context-Aware Redirected Walking Meta-Strategy](https://doi.org/10.1109/TVCG.2022.3150500) |

凡参考论文的实现，在相关函数或类旁以**代码注释**注明作者、年份、论文题名或 DOI、对应章节、公式或算法号，以及坐标系、边界、增益或 Reset 等适配差异。借鉴现有代码时进一步注明原仓库、固定提交、文件路径和许可证，按许可保留相关署名和声明。若框架已提供某个基线，标明框架提供部分与小组复现、改动和验证的部分。

## 最终交付

提交报告、可执行的全量源码及运行说明、展示 PPT，以及用于复现结论的实验配置、测试案例和数据。报告说明每项评分对应的控制器、实验或创新，并给出主要图表和不足。效果对照、复跑要求和文件核对见[进度清单](PROGRESS.md)。
