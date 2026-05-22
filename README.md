# PyBullet Robot Grasping Exercise

基于 PyBullet 物理引擎的机器人抓取仿真练习，使用 KUKA IIWA7 + Allegro 灵巧手和 Franka Panda 机器人执行抓取与放置任务。

## 项目结构

```
pybullet_exercise/
├── assets/                        # 仿真资源文件
│   ├── urdf/                      # 机器人与物体 URDF 模型
│   │   ├── kuka_allegro_description/  # KUKA IIWA7 + Allegro 灵巧手
│   │   ├── franka_description/        # Franka Panda 机械臂
│   │   └── ...
│   ├── mjcf/                      # MJCF 模型文件
│   └── textures/                  # 纹理贴图
├── pybullet_exercise/             # 练习1：机器人抓取
│   ├── main.py                    # KUKA Allegro 抓取仿真环境
│   ├── run_task.py                # 抓取任务运行入口
│   ├── constants.py               # 机器人初始关节角度常量
│   ├── test.py                    # 数据路径测试
│   ├── task/
│   │   ├── grasp.py               # Franka Panda 抓取仿真环境
│   │   └── constants.py           # 抓取任务常量
│   └── README.md
├── pybullet_exercise_2/           # 练习2：Pick-and-Place
│   ├── main.py                    # 运行入口
│   ├── task/
│   │   └── pick_and_place.py      # Pick-and-Place 仿真环境
│   └── README.md
└── requirements.txt
```

## 环境配置

```bash
# 创建 conda 环境
conda create -n pybullet python=3.9
conda activate pybullet

# 安装依赖
pip install -r requirements.txt

# 安装 pybullet_object_models（YCB 物体模型）
pip install git+https://github.com/bulletphysics/bullet3.git#subdirectory=examples/pybullet/gym/pybullet_object_models
```

## 使用方法

### 练习1：机器人抓取

```bash
cd pybullet_exercise
python run_task.py          # KUKA Allegro 抓取演示
cd task && python grasp.py  # Franka Panda 抓取演示
```

### 练习2：Pick-and-Place

```bash
cd pybullet_exercise_2
python main.py
```

## 核心功能

| 功能 | 说明 |
|------|------|
| 逆运动学（IK） | 通过 `calculateInverseKinematics` 控制末端执行器位姿 |
| 齐次变换矩阵 | 使用 4×4 变换矩阵计算预抓取位姿 `W_X_PG = W_X_O @ O_X_PG` |
| Slerp 插值 | 球面线性插值实现平滑旋转过渡 |
| 灵巧手控制 | 16 关节 Allegro 灵巧手的位置控制抓取 |
| YCB 物体 | 使用 YCB 数据集的真实物体模型进行仿真 |

## 支持的机器人

| 机器人 | 关节数 | 说明 |
|--------|--------|------|
| KUKA IIWA7 + Allegro | 23 | 7 机械臂 + 16 灵巧手 |
| Franka Panda | 9 | 7 机械臂 + 2 夹爪 |
