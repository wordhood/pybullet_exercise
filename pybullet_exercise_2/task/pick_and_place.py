import pybullet as p
import pybullet_data
import time
import os
import random
import numpy as np

from termcolor import cprint
try:
    from pybullet_object_models import ycb_objects
except ImportError:
    ycb_objects = None

from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp

LOCAL_YCB_URDFS = {
    'YcbFoamBrick': os.path.join("061_foam_brick", "061_foam_brick.urdf"),
    'YcbBanana': os.path.join("011_banana", "011_banana.urdf"),
    'YcbMug': os.path.join("025_mug", "025_mug.urdf"),
    'YcbPottedMeatCan': os.path.join("010_potted_meat_can", "010_potted_meat_can.urdf"),
}

# Allegro 灵巧手张开/闭合对捏姿态（16 关节：index, middle, ring, thumb）
ALLEGRO_OPEN_POS = [
    0.0, 0.1, 0.2, 0.1,
    0.0, 0.1, 0.2, 0.1,
    0.0, 0.1, 0.2, 0.1,
    1.5, 0.0, 0.1, 0.1,
]
ALLEGRO_CLOSE_POS = [
    0.0, 1.1, 1.2, 0.9,
    0.0, 1.1, 1.2, 0.9,
    0.0, 1.1, 1.2, 0.9,
    1.5, 0.7, 1.0, 0.9,
]
ALLEGRO_EE_OFFSET = (0.050, -0.066, 0.18)

# KUKA Allegro 机器人初始关节角度（7个机械臂关节 + 16个灵巧手关节）
KUKA_START_POS = [-1.062, -0.529, -0.843, 1.058, 0.875, -0.595, -1.382, -0.15,
                  0., 0., 0., 0.15, 0., 0., 0., 0., 0., 0., 0., 1.571, 0., 0., 0.]

# 物体坐标系到预抓取位姿的齐次变换矩阵
O_X_PG = np.array([
    [-0.30128315, -0.17094008, -0.93808739,  0.16700348],
    [-0.74595362,  0.65505938,  0.12020986,  0.00088091],
    [ 0.59395426,  0.73598689, -0.32487172,  0.18182704],
    [ 0.        ,  0.        ,  0.        ,  1.        ]
])

# 世界坐标系下的放置位姿（篮子上方的目标位姿）
W_X_P = np.array([
    [ 0.48611527, -0.37474405, -0.78946745, -0.71594822],
    [-0.48752695,  0.63345039, -0.60088109, -0.70437711],
    [ 0.72526507,  0.67698413,  0.12523208,  1.21061897],
    [ 0.        ,  0.        ,  0.        ,  1.        ]
])

# 篮子四面墙的 x/y 偏移位置
base_x = [0, 0.225, 0, -0.225]
base_y = [0.225, 0, -0.225, 0]


class PickAndPlace:
    """PyBullet Pick-and-Place 仿真环境，使用 KUKA IIWA7 + Allegro 灵巧手"""

    def __init__(self):
        # 连接 PyBullet GUI
        physicsClient = p.connect(p.GUI)
        # 设置 PyBullet 自带资源路径
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        # 设置重力加速度
        p.setGravity(0, 0, -9.8)
        # 加载地面平面
        planId = p.loadURDF("plane.urdf")

        # 场景物体初始位置
        self.init_cube_position = [0, -0.75, 0.35]
        self.init_table_position = [0, 0, 0]
        self.init_robot_position = [0, -0.8, 0.7]

        # ---- 创建篮子（放置目标） ----
        # 篮子底板
        base_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.25, 0.25, 0.025])
        base_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.25, 0.25, 0.025],
                                          rgbaColor=[0.5, 0.3, 0.1, 1])

        # 篮子四面墙
        side_shapes = []
        side_visuals = []
        link_positions = []
        link_orientations = []
        for i in range(4):
            side_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.025, 0.25, 0.3])
            side_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.025, 0.25, 0.3],
                                              rgbaColor=[0.5, 0.3, 0.1, 1])
            side_shapes.append(side_shape)
            side_visuals.append(side_visual)
            # 墙壁相对于底板的位置
            link_positions.append([base_x[i], base_y[i], 0.3])
            # 奇数墙旋转 90°
            link_orientations.append(p.getQuaternionFromEuler([0, 0, 1.57 if i % 2 == 0 else 0]))

        # 组合篮子：底板 + 4面墙
        basket_body = p.createMultiBody(
            baseMass=0,  # 静态物体
            baseCollisionShapeIndex=base_shape,
            baseVisualShapeIndex=base_visual,
            basePosition=[-0.8, -0.95, 0],  # 篮子在世界坐标系下的位置
            linkMasses=[0.1] * 4,
            linkCollisionShapeIndices=side_shapes,
            linkVisualShapeIndices=side_visuals,
            linkPositions=link_positions,
            linkOrientations=link_orientations,
            linkInertialFramePositions=[[0, 0, 0]] * 4,
            linkInertialFrameOrientations=[p.getQuaternionFromEuler([0, 0, 0])] * 4,
            linkParentIndices=[0] * 4,
            linkJointTypes=[p.JOINT_FIXED] * 4,  # 墙壁固定在底板上
            linkJointAxis=[[0, 0, 0]] * 4
        )

        # 场景物体缩放比例
        self.init_cube_scale = 0.75
        self.init_table_scale = 1.3
        self.init_robot_scale = 1.0

        # 末端执行器 link 名称
        self.ee_link_name = "iiwa7_link_7"

        # YCB 物体名称列表
        self.object_names = ['YcbFoamBrick']
        # 每隔多少步投放一个新物体
        self.drop_gap = 50
        # 工作空间范围 [x, y, z] 的最小最大值
        self.work_space = np.array([
            [-0.15, 0.15],
            [-0.38, -0.22],
            [0.85, 0.85],
        ])
        # 仿真时间步长
        self.dt = 1/240

        # 调试坐标轴开关
        self.add_debug_line = True
        self.update_debug_line_freq = 10
        self.obj_debug_axis_frame = None
        self.ee_debug_axis_frame = None

        # 关节调试滑块开关
        self.add_arm_joint_params = False

        # 创建仿真环境
        self._create_envs()

        if self.add_arm_joint_params:
            self.debug_params = self._add_arm_joint_params()

    def _add_arm_joint_params(self):
        """为每个关节添加 GUI 调试滑块"""
        debugParams = []
        for i in range(self.num_robot_joints):
            jointInfo = p.getJointInfo(self.robotId, i)
            jointName = jointInfo[1].decode("utf-8")
            lowerLimit = jointInfo[8]
            upperLimit = jointInfo[9]
            paramId = p.addUserDebugParameter(jointName, lowerLimit, upperLimit, 0)
            debugParams.append(paramId)
        return debugParams

    def _create_envs(self):
        """加载场景中的所有 URDF 模型"""
        # 加载立方体参考标记
        self.cubeId = p.loadURDF("cube.urdf", globalScaling=self.init_cube_scale,
                                 basePosition=self.init_cube_position, useFixedBase=True)
        # 加载桌面
        self.tableId = p.loadURDF("table/table.urdf", basePosition=self.init_table_position,
                                  globalScaling=self.init_table_scale)
        # 加载 KUKA Allegro 机器人 URDF
        urdf_path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                                 "assets", "urdf", "kuka_allegro_description", "kuka_allegro.urdf")
        self.robotId = p.loadURDF(
            urdf_path,
            globalScaling=self.init_robot_scale,
            basePosition=self.init_robot_position,
            useFixedBase=True,
            flags=p.URDF_MERGE_FIXED_LINKS  # 合并固定链接以提高仿真效率
        )
        self.obj_id = None

        # 获取机器人关节数量
        self.num_robot_joints = p.getNumJoints(self.robotId)

        # 查找末端执行器 link 索引
        endEffectorLinkIndex = -1
        for i in range(self.num_robot_joints):
            jointInfo = p.getJointInfo(self.robotId, i)
            if self.ee_link_name in str(jointInfo[12]):
                endEffectorLinkIndex = i
                break
        if endEffectorLinkIndex == -1:
            raise ValueError(f"{self.ee_link_name} not found in robot links.")
        self.ee_index = endEffectorLinkIndex
        for link_i in range(7, self.num_robot_joints):
            p.changeDynamics(self.robotId, link_i, lateralFriction=2.5, spinningFriction=0.5)

    def _add_obj(self, obj_name):
        """在工作空间内随机位置添加 YCB 物体"""
        init_obj_pos = np.random.random(3) * (self.work_space[:, 1] - self.work_space[:, 0]) \
                       + self.work_space[:, 0]
        flags = p.URDF_USE_INERTIA_FROM_FILE
        # 加载物体，初始姿态为绕 z 轴旋转
        if ycb_objects is not None:
            obj_urdf = os.path.join(ycb_objects.getDataPath(), obj_name, "model.urdf")
        elif obj_name in LOCAL_YCB_URDFS:
            obj_urdf = os.path.join(
                os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                "assets", "urdf", "ycb", LOCAL_YCB_URDFS[obj_name]
            )
        else:
            raise FileNotFoundError(f"Object model '{obj_name}' not found locally and pybullet_object_models is not installed.")
        obj_id = p.loadURDF(obj_urdf, init_obj_pos, [0, 0, -0.5736, 0.8192], flags=flags)
        # 设置物体摩擦力参数，提高抓取稳定性
        p.changeDynamics(obj_id, -1, lateralFriction=2.5, spinningFriction=0.5, rollingFriction=0.2)
        return obj_id

    def reset(self):
        """重置机器人到初始关节角度"""
        cprint(f">>> reset env ...", "red", "on_black")
        for i in range(self.num_robot_joints):
            p.resetJointState(self.robotId, i, targetValue=KUKA_START_POS[i])
        self.num_step = 0

    def _move_robot_dof(self, target_dof):
        """通过位置控制移动机器人到目标关节角度"""
        for j in range(self.num_robot_joints):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target_dof[j],
                force=500, positionGain=0.03, velocityGain=1
            )

    def _set_robot_dof(self, target_dof):
        """直接设置机器人关节角度（不经过控制器，用于调试）"""
        for i in range(self.num_robot_joints):
            p.resetJointState(self.robotId, i, targetValue=target_dof[i])

    def _get_X(self, pos, orn):
        """将位置和四元数转换为 4x4 齐次变换矩阵"""
        rot_max = R.from_quat(orn).as_matrix()
        new_X = np.eye(4)
        new_X[:3, :3] = rot_max  # 旋转部分
        new_X[:3, 3] = pos       # 平移部分
        return new_X

    def _X2pose(self, X):
        """将 4x4 齐次变换矩阵转换为 (位置, 四元数) 元组"""
        quat = R.from_matrix(X[:3, :3]).as_quat()
        return X[:3, 3], quat

    def get_link_pose(self, query_index):
        """获取机器人指定 link 的世界坐标位置和姿态"""
        linkState = p.getLinkState(self.robotId, query_index)
        return linkState[0], linkState[1]

    def get_actor_pose(self, actor_index):
        """获取物体在世界坐标系下的位置和姿态"""
        return p.getBasePositionAndOrientation(actor_index)

    def _move_robot_ee_pose(self, target_ee_pos, target_ee_orn):
        """通过逆运动学（IK）控制末端执行器到目标位姿"""
        jointPoses = p.calculateInverseKinematics(self.robotId, self.ee_index,
                                                  target_ee_pos, target_ee_orn)
        # 只控制 7 个机械臂关节（索引 0-6），避免覆盖灵巧手关节
        for j in range(7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=jointPoses[j],
                force=500, positionGain=0.03, velocityGain=1
            )

    def open_hand(self):
        """张开灵巧手（外展关节保持 0，拇指旋至对捏位）"""
        for j, target in enumerate(ALLEGRO_OPEN_POS, start=7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target, force=100, positionGain=0.05, velocityGain=1
            )

    def close_hand(self):
        """闭合灵巧手（四指与拇指对捏夹紧物体）"""
        for j, target in enumerate(ALLEGRO_CLOSE_POS, start=7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target, force=80, positionGain=0.05, velocityGain=0.8
            )

    def _step(self):
        """执行一步仿真：投放物体 → 回初始位 → 接近 → 抓取 → 移动到放置位 → 释放"""
        # 定期投放新物体
        if self.num_step % self.drop_gap == 0 and \
           (self.num_step // self.drop_gap) < len(self.object_names):
            self.obj_id = self._add_obj(self.object_names[self.num_step // self.drop_gap])

        # 绘制调试坐标轴
        if self.add_debug_line:
            if self.obj_id is not None:
                objPos, objOrn = self.get_actor_pose(self.obj_id)
                self.obj_debug_axis_frame = self._add_axis_frame(
                    objPos, objOrn, frame_axis_tuple=self.obj_debug_axis_frame)

            eePos, eeOrn = self.get_link_pose(self.ee_index)
            self.ee_debug_axis_frame = self._add_axis_frame(
                eePos, eeOrn, frame_axis_tuple=self.ee_debug_axis_frame, axisLength=0.2)

        # 定义各阶段步数边界
        num_step_0 = 100    # 初始等待
        num_step_1 = num_step_0 + 250    # 回到初始关节角
        num_step_2 = num_step_1 + 350    # 移动到预抓取位姿
        num_step_3 = num_step_2 + 300    # 下降到抓取位姿
        num_step_4 = num_step_3 + 250    # 闭合灵巧手抓取
        num_step_5 = num_step_4 + 450    # 移动到篮子上方放置位姿
        num_step_6 = num_step_5 + 200    # 张开灵巧手释放物体

        ox, oy, oz = ALLEGRO_EE_OFFSET
        down_orn = np.array([1.0, 0.0, 0.0, 0.0])
        place_target_pos = np.array([-0.8 + ox, -0.95 + oy, 1.05])
        if self.num_step < num_step_2:
            aabb_min, aabb_max = p.getAABB(self.obj_id)
            cx = 0.5 * (aabb_min[0] + aabb_max[0])
            cy = 0.5 * (aabb_min[1] + aabb_max[1])
            cz = 0.5 * (aabb_min[2] + aabb_max[2])
            self._pre_grasp_pos = np.array([cx + ox, cy + oy, aabb_max[2] + 0.28])
            self._grasp_target_pos = np.array([cx + ox, cy + oy, cz + oz])

        if self.num_step < num_step_1:
            # 阶段1：回到初始关节角并张开手
            self._move_robot_dof(KUKA_START_POS)
        elif self.num_step < num_step_2:
            # 阶段2：移动到预抓取位姿并张开灵巧手
            self.open_hand()
            self._move_robot_ee_pose(self._pre_grasp_pos, down_orn)
        elif self.num_step < num_step_3:
            # 阶段3：沿竖直直线平滑下降到锁定的抓取位姿
            self.open_hand()
            alpha = min(1.0, (self.num_step - num_step_2 + 1) / 220.0)
            cur_z = self._pre_grasp_pos[2] + alpha * (self._grasp_target_pos[2] - self._pre_grasp_pos[2])
            self._move_robot_ee_pose([self._grasp_target_pos[0], self._grasp_target_pos[1], cur_z], down_orn)
        elif self.num_step < num_step_4:
            # 阶段4：保持手腕稳定并柔和闭合灵巧手抓取物体
            self._move_robot_ee_pose(self._grasp_target_pos, down_orn)
            self.close_hand()
            self.grasp_pos, self.grasp_orn = self.get_link_pose(self.ee_index)
        elif self.num_step < num_step_5:
            # 阶段5：保持闭合，通过线性/Slerp 插值将物体移至篮子上方
            self.close_hand()
            alpha = min(1.0, (self.num_step - num_step_4 + 1) / (num_step_5 - num_step_4))
            start_pos = np.array(self.grasp_pos)
            # 先抬升再平移，避免拖拽桌面
            lift_height = 0.25 * np.sin(np.pi * alpha)
            target_pos = start_pos + alpha * (place_target_pos - start_pos)
            target_pos[2] += lift_height

            start_quat = R.from_quat(self.grasp_orn)
            end_quat = R.from_quat(down_orn)
            target_orn = Slerp([0, 1], R.concatenate([start_quat, end_quat]))(alpha).as_quat()
            self._move_robot_ee_pose(target_pos, target_orn)
        elif self.num_step < num_step_6:
            # 阶段6：保持在篮子上方并张开灵巧手释放物体
            self._move_robot_ee_pose(place_target_pos, down_orn)
            self.open_hand()
        else:
            # 阶段7：重新投放物体，重置循环
            self.obj_id = self._add_obj(self.object_names[0])
            self.num_step = 0

        # 如果启用调试滑块，读取滑块值覆盖控制
        if self.add_arm_joint_params:
            target_pos = []
            for i in range(self.num_robot_joints):
                target_pos.append(p.readUserDebugParameter(self.debug_params[i]))
            self._set_robot_dof(target_pos)

        # 推进仿真一步
        p.stepSimulation()
        time.sleep(self.dt)
        self.num_step += 1

    def _add_axis_frame(self, targetPos, targetOrn, axisLength=0.1, frame_axis_tuple=None):
        """在指定位置绘制 XYZ 坐标轴用于调试可视化"""
        matrix = p.getMatrixFromQuaternion(targetOrn)
        rot_matrix = np.array(matrix).reshape(3, 3)
        # 提取三个坐标轴方向
        x_axis = rot_matrix[:, 0]
        y_axis = rot_matrix[:, 1]
        z_axis = rot_matrix[:, 2]

        # 计算坐标轴终点
        x_end = np.array(targetPos) + axisLength * x_axis
        y_end = np.array(targetPos) + axisLength * y_axis
        z_end = np.array(targetPos) + axisLength * z_axis

        # 绘制坐标轴线段（红=x, 绿=y, 蓝=z）
        frame_x_axis = p.addUserDebugLine(
            targetPos, x_end.tolist(), [1, 0, 0], 2,
            replaceItemUniqueId=frame_axis_tuple[0] if frame_axis_tuple is not None else -1)
        frame_y_axis = p.addUserDebugLine(
            targetPos, y_end.tolist(), [0, 1, 0], 2,
            replaceItemUniqueId=frame_axis_tuple[1] if frame_axis_tuple is not None else -1)
        frame_z_axis = p.addUserDebugLine(
            targetPos, z_end.tolist(), [0, 0, 1], 2,
            replaceItemUniqueId=frame_axis_tuple[2] if frame_axis_tuple is not None else -1)

        return frame_x_axis, frame_y_axis, frame_z_axis

    def run(self):
        """运行 Pick-and-Place 演示循环"""
        self.reset()
        while True:
            self._step()
