import numpy as np


def matrix_to_rpy_dx_dy_dz(T):
    """
    将 4x4 齐次变换矩阵分解为 roll, pitch, yaw 和 dx, dy, dz。
    
    参数:
        T: 4x4 齐次变换矩阵 (numpy.ndarray)
    
    返回:
        roll, pitch, yaw (弧度), dx, dy, dz
    """
    # 提取旋转矩阵 R 和平移向量 t
    R = T[:3, :3]  # 3x3 旋转矩阵
    t = T[:3, 3]   # 3x1 平移向量
    
    # 计算欧拉角 (roll, pitch, yaw)
    # 注意：这里假设旋转顺序是 ZYX（即 Rz * Ry * Rx）
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)  # 避免除以 0（万向锁）
    
    if not np.isclose(sy, 0):  # 非万向锁情况
        roll = np.arctan2(R[2, 1], R[2, 2])  # 绕 X 轴的旋转
        pitch = np.arctan2(-R[2, 0], sy)     # 绕 Y 轴的旋转
        yaw = np.arctan2(R[1, 0], R[0, 0])   # 绕 Z 轴的旋转
    else:  # 万向锁情况（pitch ≈ ±90°）
        roll = 0  # 可以设为 0 或其他默认值
        pitch = np.arctan2(-R[2, 0], sy)     # 绕 Y 轴的旋转
        yaw = np.arctan2(-R[0, 1], R[0, 2])  # 绕 Z 轴的旋转（可能不准确）
    
    # 提取平移分量
    dx, dy, dz = t
    
    return roll, pitch, yaw, dx, dy, dz

def getT(roll, pitch, yaw, x, y, z):
    # Create rotation matrices for each axis
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(roll), -np.sin(roll)],
                   [0, np.sin(roll), np.cos(roll)]])
    
    Ry = np.array([[np.cos(pitch), 0, np.sin(pitch)],
                   [0, 1, 0],
                   [-np.sin(pitch), 0, np.cos(pitch)]])
    
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                   [np.sin(yaw), np.cos(yaw), 0],
                   [0, 0, 1]])
    
    # Combine the rotation matrices (order matters: Rz * Ry * Rx)
    R = np.dot(Rz, np.dot(Ry, Rx))
    
    # Create the translation vector
    t = np.array([x, y, z])
    
    # Combine rotation and translation into a 4x4 transformation matrix
    T = np.eye(4)
    T[:3, :3] = R  # Set the rotation part
    T[:3, 3] = t   # Set the translation part
    
    return T

# Example usage:
h2c_roll =  -1.80908635  # Convert degrees to radians if needed
h2c_pitch = -0.03602616
h2c_yaw = 3.03951451
h2c_x, h2c_y, h2c_z = -0.30538366, -0.73692982, -0.38681421 

h2c_T = getT(h2c_roll, h2c_pitch, h2c_yaw, h2c_x, h2c_y, h2c_z)


c2e_roll = -3.11101231  # Convert degrees to radians if needed
c2e_pitch = -1.38954034
c2e_yaw = -1.53759792
c2e_x, c2e_y, c2e_z = 0.07546054, -0.92641786, -1.06910134 

c2e_T = getT(c2e_roll, c2e_pitch, c2e_yaw, c2e_x, c2e_y, c2e_z)
print(c2e_T@h2c_T)
print(matrix_to_rpy_dx_dy_dz(c2e_T @ h2c_T))
print(matrix_to_rpy_dx_dy_dz(np.linalg.inv(h2c_T)@np.linalg.inv(c2e_T)))