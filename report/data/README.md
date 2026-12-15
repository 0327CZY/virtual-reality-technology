# 报告数据

- verified_summary.json 保存主基准、平滑、在线与多人实验汇总及原始数据哈希。
- baseline_trajectories.json 和 cooperative_trajectories.json 保存代表性场景的轨迹及重置事件。
- signal.json 保存三种方法在开发场景 dev_obstacle_loop 第 15–35 秒的曲率绘图数据。

在仓库根目录运行 `python report/structured/redraw.py` 即可用上述数据重绘。请保留这些输入文件。原始实验归档保留在本地，不随 Git 分发。
