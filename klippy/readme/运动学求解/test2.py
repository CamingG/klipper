
import numpy as np
from scipy.spatial.transform import Rotation

# 固定平台锚点（电机摆臂中心点）在世界坐标系中的坐标
A = np.array([
    [1, 0, 0],
    [0.5, np.sqrt(3)/2, 0],
    [-0.5, np.sqrt(3)/2, 0],
    [-1, 0, 0],
    [-0.5, -np.sqrt(3)/2, 0],
    [0.5, -np.sqrt(3)/2, 0]
])

# 动平台锚点在动平台坐标系中的坐标
B = np.array([
    [0.5, 0, 0],
    [0.25, np.sqrt(3)/4, 0],
    [-0.25, np.sqrt(3)/4, 0],
    [-0.5, 0, 0],
    [-0.25, -np.sqrt(3)/4, 0],
    [0.25, -np.sqrt(3)/4, 0]
])

# 摆臂长度
link_length = 2.0

def inverse_kinematics(position, quaternion):
    """
    计算6-RSS并联机器人的运动学逆解
    :param position: 动平台中心位置 [x, y, z]
    :param quaternion: 动平台姿态四元数 [w, x, y, z]
    :return: 各支链的摆角（弧度）
    """
    # 四元数归一化
    quaternion = quaternion / np.linalg.norm(quaternion)
    
    # 转换为旋转矩阵
    R = Rotation.from_quat(quaternion).as_matrix()
    
    # 计算动平台锚点在世界坐标系中的坐标
    B_world = position + R @ B.T
    B_world = B_world.T  # 转置为 (6, 3) 矩阵
    
    # 计算各支链的摆角
    angles = []
    for i in range(6):
        # 向量 A_i 到 B_i^w
        vec = B_world[i] - A[i]
        # 计算摆角（与 z 轴的夹角）
        angle = np.arccos(vec[2] / link_length)
        angles.append(angle)
    
    return np.array(angles)

# 示例：动平台在初始位置，姿态为单位四元数
position = np.array([0, 0, 2])
quaternion = np.array([1, 0, 0, 0])  # 单位四元数，无旋转

angles = inverse_kinematics(position, quaternion)
print("各支链摆角（弧度）:", angles)
print("各支链摆角（度）:", np.degrees(angles))