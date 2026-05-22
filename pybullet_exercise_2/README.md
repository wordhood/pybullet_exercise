# PyBullet Pick-and-Place 练习

基于 PyBullet 的 Pick-and-Place 仿真，使用 KUKA IIWA7 + Allegro 灵巧手实现物体抓取并放置到篮子中。

## 依赖

```bash
pip install pybullet pybullet_object_models termcolor numpy scipy
```

## 文件说明

| 文件 | 说明 |
|------|------|
| `main.py` | Pick-and-Place 运行入口 |
| `task/pick_and_place.py` | Pick-and-Place 仿真环境核心实现 |

## 使用方法

```bash
python main.py
```

## 注意

- 机器人 URDF 路径已改为相对路径，自动从 `../../assets/urdf/` 加载
- 场景中包含一个用 `createMultiBody` 创建的篮子（放置目标）
- 移动阶段使用 Slerp（球面线性插值）实现平滑的旋转过渡
