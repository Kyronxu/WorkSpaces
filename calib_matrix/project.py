import cv2
import numpy as np
import math
import random

# 基于pnp的标定程序，需要输入成对的lidar坐标点-像素坐标点，相机矩阵、畸变参数
def isRotationMatrix(R):
    Rt = np.transpose(R)
    shouldBeldentity = np.dot(Rt, R)
    I = np.identity(3, dtype=R.dtype)
    n = np.linalg.norm(I - shouldBeldentity)
    return n < 1e-6
def rotationMatrixToEulerAngles(R):
    assert (isRotationMatrix(R))

    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])

    singular = sy < 1e-6
    x=1
    y=2
    z=3
    if not singular:
        x = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(-R[2, 0], sy)
        z = math.atan2(R[1, 0], R[0, 0])
    else:
        x = math.atan2(-R[1, 2], R[1, 1])
        y = math.atan2(-R[2, 0], sy)
        z = 0
    return np.array([x, y, z])

# 输入图像2d点坐标
image_points = np.array(
    [   
     [556,216],
     [646,239],
     [752,223],
     [618,172],
     [475,136]   
    ], dtype=np.double)
 # 输入点云3d点坐标
lidar_points = np.array(
    [
     [-1.825095,15.450119,-1.763974],
     [-0.073424,9.737625,-1.330489],
     [1.569342,11.712082,-1.635572],
     [-0.198329,13.499710,-0.627223],
     [-3.968497,16.355541,0.173907]
    ], dtype=np.double)


points_num = lidar_points.shape[0]
# # 输入相机内参矩阵
camera_matrix = np.array(
    [[863.968, 0.00, 639.284],
     [0.00, 869.693, 398.108],
     [0, 0, 1]], dtype=np.double)

# 输入相机畸变参数
dist_coeffs = np.array([-0.411211, 0.134451, -0.09791, 0.001353, 0.00], dtype=np.double)

# SOLVEPNP_ITERATIVE至少输入6组点对
# SOLVEPNP_SQPNP至少输入4组点对
# SOLVEPNP_EPNP至少输入三组点对
# methods = ("SOLVEPNP_ITERATIVE", "SOLVEPNP_EPNP", "SOLVEPNP_SQPNP")
methods = ("SOLVEPNP_EPNP", "SOLVEPNP_SQPNP")
for method in methods:
    (success, rotation_vector, translation_vector) = cv2.solvePnP(lidar_points, image_points, camera_matrix, dist_coeffs, flags=getattr(cv2,method))
    assert rotation_vector.all(),"solvePnP was unsuccessful"

    projected_points,_ = cv2.projectPoints(lidar_points,rotation_vector,translation_vector,camera_matrix,dist_coeffs)
    print("projected_points:\n {0}".format(projected_points))

    if np.max(np.abs(np.squeeze(projected_points) - image_points)) < 1e-6:
        print(f"solvePnP method {method} produces correct results")
    else:
        err = np.linalg.norm(np.squeeze(projected_points) - image_points, axis=1)
        print(f"solvePnP method {method} produces incorrect results (off by {np.max(err):.3g} pixels)\n")
    print("Rotation Vector:\n {0}".format(rotation_vector))
    rotM = cv2.Rodrigues(rotation_vector)[0]
    print("rotM :\n {0}".format(rotM))
    rotEuler = rotationMatrixToEulerAngles(rotM)
    print("EulerAngle :\n {0}".format(rotEuler))

    print("Translation Vector:\n {0}".format(translation_vector))
    
 # 验证结果
lidar_points = np.array(
    [   
     [-1.825095,15.450119,-1.763974],
     [-0.073424,9.737625,-1.330489],
     [1.569342,11.712082,-1.635572],
     [-0.198329,13.499710,-0.627223],
     [-3.968497,16.355541,0.173907]
    ], dtype=np.double)

projected_points,_ = cv2.projectPoints(lidar_points,rotation_vector,translation_vector,camera_matrix,dist_coeffs)

import matplotlib.pyplot as plt
# %matplotlib inline

# img_path = '/media/aes/shared/dataset/7.17-jvrong/2024-07-17-16-37-17_0.jpg'
img_path = '/home/xcmg/DATA_BAG/20250402/10.jpg'
img_bgr = cv2.imread(img_path)

for i in range(points_num+1):
    x = int(projected_points[i,0,0])
    y = int(projected_points[i,0,1])   
    cv2.circle(img_bgr,(x,y),3,[255,255,0],-1)
 
    x = int(image_points[i,0])
    y = int(image_points[i,1])
    cv2.circle(img_bgr,(x,y),3,[255,0,0],-1)

plt.imshow(img_bgr[:,:,::-1])
plt.show()