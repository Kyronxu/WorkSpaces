import numpy as np
from scipy.spatial.transform import Rotation

def rpy_xyz_to_quaternion(rpy_xyz):
    """
    参数
    ----
    rpy_xyz : list or np.ndarray, shape (6,)
        [roll, pitch, yaw, dx, dy, dz]  相机 → 雷达
        角度单位为弧度，位移单位为米

    返回
    ----
    q : np.ndarray, shape (4,)
        四元数 [qx, qy, qz, qw] 对应旋转部分
    T : np.ndarray, shape (4,4)
        4×4 齐次变换矩阵 T_cr (相机坐标系 → 雷达坐标系)
    """
    roll, pitch, yaw, dx, dy, dz = rpy_xyz

    # 旋转矩阵 R_cr (3×3)
    R = Rotation.from_euler('xyz', [roll, pitch, yaw], degrees=False).as_matrix()

    # 平移向量 t_cr (3×1)
    t = np.array([[dx], [dy], [dz]])

    # 4×4 齐次变换矩阵
    T = np.eye(4)
    T[0:3, 0:3] = R
    T[0:3, 3:4] = t

    # 提取四元数
    q = Rotation.from_matrix(R).as_quat()  # [qx, qy, qz, qw]

    return q, T


# ----------------- demo -----------------
if __name__ == "__main__":
    # 示例输入 (单位: 弧度, 米)
    rpy_xyz = [0.1, -0.05, 0.2, 0.5, -0.3, 1.2]

    q, T = rpy_xyz_to_quaternion(rpy_xyz)

    print("旋转四元数 [qx, qy, qz, qw]:")
    print(q)
    print("\n4×4 齐次变换矩阵 T_cr:")
    print(T)