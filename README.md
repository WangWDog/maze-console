# Maze 可视化控制台

Windows 端提供任务编辑和本机 HTTP 服务，console 目录由 WSL 执行。先按 maze-ros2 仓库的说明搭建仿真环境。Windows 需要 Python 3、Pillow 和 PyYAML。发行版名称为 Ubuntu-24.04。

在 WSL 中从本仓库根目录部署到新建的 ROS 工程。若已有 console 目录，请先备份，避免覆盖现有工程。

```bash
lab=~/ros/turtlebot4_warehouse_ws/maze_lab
mkdir "$lab/console" && cp console/* "$lab/console/"
cd "$lab"
python3 console/prepare.py
```

在 Windows 仓库目录运行 Start-Maze.cmd。访问 http://127.0.0.1:8786/ 。详细操作见使用说明.md。新安装不带历史任务，首次运行后才有记录。
