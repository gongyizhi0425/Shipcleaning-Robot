# shipcleaner

一个适合直接上传到 GitHub 的总仓库（monorepo），包含真实机器人代码和仿真代码两个部分。

## 目录结构

```text
shipcleaner_github/
├── robot_code/              # 真机 ROS 2 代码与运行环境
│   ├── Dockerfile
│   ├── docker-compose.yml
│   └── readme.md
├── simulation/              # Gazebo / ROS 2 仿真环境
│   ├── Dockerfile
│   ├── docker-compose.yml
│   └── readme.md
├── project_summary.md       # 项目总结文档
├── system_flowchart.mmd     # 系统流程图
├── .gitignore
└── README.md
```

## 说明

- `robot_code/` 用于真实机器人（MentorPi / Wowbao 相关）运行。
- `simulation/` 用于 Gazebo 仿真与测试。
- 这两个目录保留各自独立的 Docker 环境，放在同一个 GitHub 仓库里是合适的。
- 本仓库已经去掉旧的 Git 元数据，避免出现嵌套仓库问题。
- `simulation/src/gazebo_map_creator` 在这个新仓库中按普通代码保存，不再作为 Git submodule 管理。

## 已清理内容

以下内容没有拷贝进这个新仓库，后续运行时会自动重新生成或可手动生成：

- 各类 `.git` / `.gitmodules`
- `build/`, `install/`, `log/`
- `rosbags/`, `figures/`, `optimization_results/`
- `.agents/`, `.codex/`, `.vscode/`

## 快速开始

### 1. 真机环境

```bash
cd robot_code
docker compose up --build
```

如果镜像已经构建过，只是删了编译产物，通常也可以直接：

```bash
docker compose up
```

### 2. 仿真环境

```bash
cd simulation
docker compose up --build
```

## 提交到新的 GitHub 仓库

在这个目录下执行：

```bash
git init
git branch -M main
git add .
git commit -m "Initial commit"
git remote add origin https://github.com/<your-username>/<your-repo>.git
git push -u origin main
```

## 备注

如果你后面希望：

- 给根目录再加一个统一的 `docker-compose.yml`
- 统一中英文文档
- 把 `robot_code` / `simulation` 的启动方式整理成一份标准说明

可以继续在这个新仓库上再整理一版。
