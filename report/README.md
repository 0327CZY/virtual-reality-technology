# 重定向行走仿真报告

[七页报告](../docs/RDW-structured.pdf) · [LaTeX 主文件](structured/main.tex) · [多人实验记录](../docs/data/cooperative.csv)

从仓库根目录运行以下命令。图表的 TeX 源文件已经随仓库提供，直接编译时可跳过第一步。

1. 运行 `python report/structured/redraw.py` 重绘数据图并生成可上传 Overleaf 的本地压缩包。
2. 进入 `report/structured`，运行 `latexmk -xelatex -outdir=build main.tex`。使用包含 ctex、Fandol、TikZ、adjustbox 的 TeX Live 环境。
3. Windows 用户也可以运行 `report/structured/build-windows.cmd`，它会把成稿复制到 docs。

图 5 使用 data/signal.json 中 dev_obstacle_loop 的 15–35 秒步行记录。其他图表依据 data 中的汇总与代表轨迹生成。review/replay24.json 记录 24 个测试场景和 6 个开发场景各 10 种方法的复核结果，依次比较完成状态、重置次数、虚拟里程和曲率总变差。scripts 下的全量核查工具需要额外的原始实验目录，编译报告和重绘图表均无需这些目录。
