import numpy as np
from scipy.optimize import least_squares
# 参数初始化
L_BASE = 0.5      # 底座半径
L_PLATFORM = 0.2   # 平台半径
H_OFFSET = 0.3     # 高度偏移量
def forward_kinematics(q):
    """
    正运动学计算：根据关节角度 q 返回末端执行器的位置和姿态。
    :param q: 关节角度数组 (numpy array)
    :return: 末端执行器的位置和姿态 (tuple of position vector and quaternion)
    """
    pos = []
    quat = []
    for theta in q:
        alpha = L_BASE * np.cos(theta / 360 * np.pi)
        beta = L_BASE * np.sin(theta / 360 * np.pi)
        gamma = H_OFFSET + L_PLATFORM
        
        pos.append([alpha, beta, gamma])
        
        # 简单设定固定朝向
        quat.append([1., 0., 0., 0.])
    return np.mean(pos, axis=0), np.mean(quat, axis=0)
def error_function(q, target_position, target_orientation):
    """
    错误函数定义：衡量当前状态与目标状态之间的差异。
    :param q: 当前关节角度 (list or numpy array)
    :param target_position: 目标位置 (numpy array)
    :param target_orientation: 目标方向 (quaternion format, list or numpy array)
    :return: 综合误差值 (float)
    """
    current_pos, current_quat = forward_kinematics(q)
    
    # 计算位置偏差平方和
    pos_error = np.linalg.norm(current_pos - target_position)**2
    
    # 四元数距离公式
    w_diff = abs(target_orientation[0]*current_quat[0] +
                 target_orientation[1]*current_quat[1] +
                 target_orientation[2]*current_quat[2] +
                 target_orientation[3]*current_quat[3])
    ori_error = min(2*(1-w_diff), 4) ** 2
    
    return pos_error + ori_error
def inverse_kinematics(target_position, target_orientation, initial_guess=None):
    """
    反运动学求解主函数。
    :param target_position: 目标位置坐标 (numpy array)
    :param target_orientation: 目标方向 (quaternion format, list or numpy array)
    :param initial_guess: 初始猜测值，默认随机生成 (optional, default None)
    :return: 最优关节角度配置 (numpy array)
    """
    if not initial_guess:
        initial_guess = np.random.uniform(-np.pi, np.pi, size=(6,))
    
    result = least_squares(
        fun=lambda q: error_function(q, target_position, target_orientation),
        x0=initial_guess,
        bounds=(-np.pi, np.pi))
    
    return result.x
# 示例运行
target_x = np.array([0.3, 0.4, 0.5])       # 设定目标位置
target_q = np.array([1., 0., 0., 0.])       # 单位四元数表示水平放置
solution = inverse_kinematics(target_x, target_q)
print("Optimal Joint Angles:", solution)