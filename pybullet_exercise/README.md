# PyBullet 抓取练习

基于 PyBullet 物理引擎的机器人抓取仿真练习，使用 KUKA Allegro 和 Franka Panda 机器人执行抓取任务。

## 依赖

```bash
pip install pybullet pybullet_object_models termcolor numpy scipy
```

## 文件说明

| 文件 | 说明 |
|------|------|
| `main.py` | KUKA Allegro 机器人抓取仿真环境 |
| `run_task.py` | 抓取任务运行入口 |
| `constants.py` | 机器人初始关节角度常量 |
| `test.py` | pybullet_object_models 数据路径测试 |
| `task/grasp.py` | Franka Panda 机器人抓取仿真环境 |
| `task/constants.py` | 抓取任务常量（初始关节角、预抓取变换矩阵） |

## 使用方法

```bash
# 运行 KUKA Allegro 抓取演示
python run_task.py

# 运行 Franka Panda 抓取演示
cd task && python grasp.py

# 测试数据路径
python test.py
```

## 注意

- 机器人 URDF 路径已改为相对路径，自动从 `../assets/urdf/` 加载
- `task/grasp.py` 使用 PyBullet 自带的 `franka_panda/panda.urdf`，无需额外路径
