import os
import pybullet_object_models
from pybullet_object_models import ycb_objects
from pybullet_object_models import graspa_layouts
from pybullet_object_models import superquadric_objects

# 打印各数据集的资源路径
print(ycb_objects.getDataPath())
print(graspa_layouts.getDataPath())
print(superquadric_objects.getDataPath())

# 示例：获取 YCB 物体的 URDF 文件路径
obj_name = 'YcbBanana'
path_to_urdf = os.path.join(ycb_objects.getDataPath(), obj_name, "model.urdf")
