# 第三方资料与实现出处

项目运行只需 Python 标准库。控制器注释记录复现时对应的论文、原作者实现和接口适配，完整参考文献见[项目说明](../README.md#论文与代码出处)。

| 参考资料 | 项目中的用途与许可记录 |
| --- | --- |
| [OpenRDW 固定版本](https://github.com/yaoling1997/OpenRDW/tree/2291fcb918f0136ce60a55d1b3448ec2d603d546) | S2C、S2O 的目标几何和阻尼逻辑以 Python 重写，见 [controllers.py](../../rdw_sim/controllers.py)。保留参考版本的 [Apache 2.0 许可证](OpenRDW-LICENSE.txt)。 |
| [pasumi 固定版本](https://github.com/pasumi/pasumi/tree/4f41dbed758985b7541f35aa5e94499cd89beb30) | 依据 ARC 论文编写 Python 控制器，另用作者 C++ 源码核对曲率半径和增益方向。该版本根目录的 `LICENSE` 未找到。项目包含独立的仿真接口和 Python 实现。 |
| [EasyRDW-Web 固定版本](https://github.com/MoonstoneF/EasyRDW-Web/tree/10a2641758b7f633a8b2a3480a87d9de83882aad) | 核对输入字段与控制器接口约定。该版本根目录的 `LICENSE` 未找到。项目运行使用自己的仿真框架和场景。 |
