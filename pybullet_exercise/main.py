import pybullet as p
import pybullet_data
import time
import os
import random
import numpy as np

from termcolor import cprint
from task.constants import KUKA_START_POS, O_X_PG
try:
    from pybullet_object_models import ycb_objects
except ImportError:
    ycb_objects = None

from scipy.spatial.transform import Rotation as R

LOCAL_YCB_URDFS = {
    'YcbFoamBrick': os.path.join("061_foam_brick", "061_foam_brick.urdf"),
    'YcbBanana': os.path.join("011_banana", "011_banana.urdf"),
    'YcbMug': os.path.join("025_mug", "025_mug.urdf"),
    'YcbPottedMeatCan': os.path.join("010_potted_meat_can", "010_potted_meat_can.urdf"),
}

# Allegro 灵巧手张开/闭合对捏姿态（16 关节：index, middle, ring, thumb）
# 外展关节 (7, 11, 15) 保持 0.0，拇指旋转关节 (19) 设 1.5 与其余手指对捏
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
# 指尖对捏中心相对 iiwa7_link_7 的实测偏移补偿（竖直朝下时）
ALLEGRO_EE_OFFSET = (0.040, -0.055, 0.170)


class PBGraspEnv:
    """PyBullet 抓取仿真环境，使用 KUKA Allegro 机器人执行抓取任务"""

    def __init__(self):
        # 连接 PyBullet GUI
        physicsClient = p.connect(p.GUI)
        # 设置 PyBullet 自带资源路径（plane.urdf, table 等）
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        # 设置重力加速度
        p.setGravity(0, 0, -10)
        # 加载地面平面
        planeId = p.loadURDF("plane.urdf")

        # 场景物体初始位置
        self.init_cube_position = [0, -1, 0.38]
        self.init_table_position = [0, 0, 0]
        self.init_robot_position = [0, -0.75, 0.75]

        # 场景物体缩放比例
        self.init_cube_scale = 0.75
        self.init_table_scale = 1.3
        self.init_robot_scale = 1.0

        # 末端执行器 link 名称
        self.ee_link_name = "iiwa7_link_7"

        # YCB 物体名称列表，用于随机投放
        self.object_names = ['YcbFoamBrick']
        # 每隔多少步投放一个新物体
        self.drop_gap = 50
        # 工作空间范围 [x, y, z] 的最小最大值
        self.work_space = np.array([
            [-0.25, 0.25],
            [-0.3, 0.05],
            [0.8, 1],
        ])
        # 仿真时间步长
        self.dt = 1/240

        # 调试坐标轴开关
        self.add_debug_line = False
        self.update_debug_line_freq = 10
        self.obj_debug_axis_frame = None
        self.ee_debug_axis_frame = None

        # 关节调试滑块开关
        self.add_arm_joint_params = False

        # 创建仿真环境
        self._create_envs()

        # 如果启用，添加关节角度调试滑块
        if self.add_arm_joint_params:
            self.debug_params = self._add_arm_joint_params()

    def _add_arm_joint_params(self):
        """为每个关节添加 GUI 调试滑块，用于手动控制关节角度"""
        debugParams = []
        for i in range(self.num_robot_joints):
            jointInfo = p.getJointInfo(self.robotId, i)
            jointName = jointInfo[1].decode("utf-8")  # 关节名称
            lowerLimit = jointInfo[8]  # 关节下限
            upperLimit = jointInfo[9]  # 关节上限
            # 在 GUI 中添加滑块控件
            paramId = p.addUserDebugParameter(jointName, lowerLimit, upperLimit, 0)
            debugParams.append(paramId)
        return debugParams

    def _create_envs(self):
        """加载场景中的所有 URDF 模型：立方体、桌面、机器人"""
        # 加载立方体（固定基座，仅作参考标记）
        self.cubeId = p.loadURDF("cube.urdf", globalScaling=self.init_cube_scale,
                                  basePosition=self.init_cube_position, useFixedBase=True)
        # 加载桌面
        self.tableId = p.loadURDF("table/table.urdf", basePosition=self.init_table_position,
                                   globalScaling=self.init_table_scale)
        # 加载 KUKA Allegro 机器人 URDF
        urdf_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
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
        cprint(f"Number of Joints: {self.num_robot_joints}", "blue")

        # 查找末端执行器 link 索引
        endEffectorLinkIndex = -1
        for i in range(self.num_robot_joints):
            jointInfo = p.getJointInfo(self.robotId, i)
            if self.ee_link_name in str(jointInfo[12]):  # jointInfo[12] 是 link 名称
                endEffectorLinkIndex = i
                break
        if endEffectorLinkIndex == -1:
            raise ValueError(f"{self.ee_link_name} not found in robot links.")
        self.ee_index = endEffectorLinkIndex
        for link_i in range(7, self.num_robot_joints):
            p.changeDynamics(self.robotId, link_i, lateralFriction=3.0, spinningFriction=0.6)

    def reset(self):
        """重置机器人到初始关节角度"""
        cprint(f">>> reset env ...", "red", "on_black")
        cprint(f"Number of joints: {self.num_robot_joints}", "yellow")
        cprint(f"KUKA_START_POS length: {len(KUKA_START_POS)}", "yellow")
        for i in range(self.num_robot_joints):
            p.resetJointState(self.robotId, i, targetValue=KUKA_START_POS[i])
        self.num_step = 0

    def _move_robot_dof(self, target_dof):
        """通过位置控制移动机器人到目标关节角度"""
        for j in range(self.num_robot_joints):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target_dof[j],
                force=500,          # 最大力矩
                positionGain=0.03,  # 位置增益
                velocityGain=1      # 速度增益
            )

    def _move_robot_ee_pose(self, target_ee_pos, target_ee_orn):
        """通过逆运动学（IK）控制末端执行器到目标位姿"""
        jointPoses = p.calculateInverseKinematics(self.robotId, self.ee_index,
                                                  target_ee_pos, target_ee_orn)
        # 只控制机械臂的 7 个关节（索引 0-6），不覆盖灵巧手关节
        for j in range(7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=jointPoses[j],
                force=500, positionGain=0.05, velocityGain=1
            )

    def _add_obj(self, obj_name):
        """在工作空间内随机位置添加 YCB 物体"""
        # 在工作空间范围内随机生成位置
        init_obj_pos = np.random.random(3) * (self.work_space[:, 1] - self.work_space[:, 0]) \
                       + self.work_space[:, 0]
        flags = p.URDF_USE_INERTIA_FROM_FILE  # 使用 URDF 中的惯性参数
        cprint(f"add obj: {obj_name}", "cyan")
        if ycb_objects is not None:
            obj_urdf = os.path.join(ycb_objects.getDataPath(), obj_name, "model.urdf")
        elif obj_name in LOCAL_YCB_URDFS:
            obj_urdf = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "assets", "urdf", "ycb", LOCAL_YCB_URDFS[obj_name]
            )
        else:
            raise FileNotFoundError(f"Object model '{obj_name}' not found locally and pybullet_object_models is not installed.")
        obj_id = p.loadURDF(obj_urdf, init_obj_pos, flags=flags)
        p.changeDynamics(obj_id, -1, lateralFriction=3.0, spinningFriction=0.6, rollingFriction=0.2)
        return obj_id

    def _step(self):
        """执行一步仿真：投放物体 → 接近 → 下降 → 抓取 → 抬升"""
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

        # 在预抓取阶段结束时锁定目标位姿，避免指尖轻触物体后反复追逐弹出
        ox, oy, oz = ALLEGRO_EE_OFFSET
        if self.num_step < 600:
            aabb_min, aabb_max = p.getAABB(self.obj_id)
            cx = 0.5 * (aabb_min[0] + aabb_max[0])
            cy = 0.5 * (aabb_min[1] + aabb_max[1])
            cz = 0.5 * (aabb_min[2] + aabb_max[2])
            self._down_orn = [1, 0, 0, 0]
            self._pre_grasp_pos = [cx + ox, cy + oy, aabb_max[2] + 0.28]
            self._grasp_pos = [cx + ox, cy + oy, cz + oz]

        # 分阶段执行抓取流程
        if self.num_step < 600:
            # 阶段1：张开灵巧手并移动到预抓取位姿
            self._open_gripper()
            self._move_robot_ee_pose(self._pre_grasp_pos, self._down_orn)
            if self.add_arm_joint_params:
                target_pos = []
                for i in range(self.num_robot_joints):
                    target_pos.append(p.readUserDebugParameter(self.debug_params[i]))
                self._move_robot_dof(target_pos)
        elif self.num_step < 1000:
            # 阶段2：保持张开并沿竖直直线平滑下降到锁定的抓取高度
            self._open_gripper()
            alpha = min(1.0, (self.num_step - 600 + 1) / 300.0)
            cur_z = self._pre_grasp_pos[2] + alpha * (self._grasp_pos[2] - self._pre_grasp_pos[2])
            self._move_robot_ee_pose([self._grasp_pos[0], self._grasp_pos[1], cur_z], self._down_orn)
        elif self.num_step < 1300:
            # 阶段3：保持手腕稳定并柔和闭合灵巧手形成对捏抓取
            self._move_robot_ee_pose(self._grasp_pos, self._down_orn)
            self._close_gripper()
            self.grasp_pos, self.grasp_orn = self.get_link_pose(self.ee_index)
        elif self.num_step < 1600 and self.num_step >= 1300:
            # 阶段4：保持夹爪闭合，沿 z 轴缓慢抬升
            self._close_gripper()
            self._move_robot_ee_pose(
                (self.grasp_pos[0], self.grasp_pos[1],
                 self.grasp_pos[2] + 0.001 * (self.num_step - 1300)),  # 每步上升 0.001m
                self.grasp_orn
            )
        else:
            # 阶段5：保持夹爪闭合
            self._close_gripper()

        # 推进仿真一步
        p.stepSimulation()
        time.sleep(self.dt)
        self.num_step += 1

    def run(self):
        """运行抓取演示循环"""
        self.reset()
        while True:
            self._step()

    def _open_gripper(self):
        """张开灵巧手（外展关节保持 0，拇指旋至对捏位）"""
        for j, target in enumerate(ALLEGRO_OPEN_POS, start=7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target, force=100, positionGain=0.05, velocityGain=1
            )

    def _close_gripper(self):
        """闭合灵巧手（四指与拇指对捏夹紧物体）"""
        for j, target in enumerate(ALLEGRO_CLOSE_POS, start=7):
            p.setJointMotorControl2(
                self.robotId, j, p.POSITION_CONTROL,
                targetPosition=target, force=100, positionGain=0.06, velocityGain=0.9
            )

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
