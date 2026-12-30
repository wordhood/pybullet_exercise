import os
try:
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
    print("示例 URDF:", path_to_urdf)
except ImportError:
    local_ycb_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "assets", "urdf", "ycb"
    )
    print("pybullet_object_models 未安装，回退检查本地 YCB 资源路径:", local_ycb_dir)
    if os.path.isdir(local_ycb_dir):
        for entry in sorted(os.listdir(local_ycb_dir)):
            urdf_path = os.path.join(local_ycb_dir, entry, f"{entry}.urdf")
            if os.path.isfile(urdf_path):
                print("  OK:", urdf_path)
    else:
        raise FileNotFoundError(f"未找到本地 YCB 目录: {local_ycb_dir}")
