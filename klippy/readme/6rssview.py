import numpy as np
import transforms3d as t3d
import math
import tkinter as tk
from tkinter import ttk, messagebox
import matplotlib.pyplot as plt
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Microsoft YaHei"]
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection 
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

class RSS6Robot:
    """6自由度机器人类，支持显示所有解"""
    def __init__(self, at, pt, rT, La, Lb):
        self.aT = at
        self.pT = pt
        self.rT = rT
        self.La = La
        self.Lb = Lb
        self.all_angles = None  # 存储所有电机的所有解
        self.current_angles = None  # 保留一个当前解用于兼容，但主要用all_angles
        self.La2 = self.La**2
        self.Lb2 = self.Lb**2
        self.CosrT = np.cos(self.rT*math.pi/180)
        self.SinrT = np.sin(self.rT*math.pi/180)
        
    def _apply_transformation(self, points, tx, ty, tz, angle_x, angle_y, angle_z):
        translation = np.array([tx, ty, tz])
        R_total = t3d.euler.euler2mat(math.radians(angle_x),
                                      math.radians(angle_y),
                                      math.radians(angle_z),
                                      axes='sxyz')
        
        points_rotated = (R_total @ points.T).T
        points_transformed = points_rotated + translation
        return points_transformed

    def _solve_omega(self,P,A,cosTheta,sinTheta):
    #    print("求解：" + "固定锚点：" +str(P) + "浮动锚点" + str(A) + " COS：" + str(cosTheta) + "Sin" + str(sinTheta))
        x = A[0] - P[0]
        y = A[1] - P[1]
        z = A[2] - P[2]
        norm_sq = x**2 + y**2 + z**2
        W = (self.Lb2 - self.La2 - norm_sq) / 2.0
        U = self.La * (x * cosTheta + y * sinTheta)
        V = -self.La * z 
    
        a, b, c = U, V, W
        solutions = []
        R = math.hypot(a, b)
        
        if R < 1e-9:
            if abs(c) < 1e-9:
                solutions.append(0.0)
        else:
            if abs(c) > R + 1e-9:
                return solutions
            
            try:
                phi = math.atan2(b, a)
                theta_omega = math.acos(max(-1.0, min(1.0, c / R)))
            except:
                return solutions

            omega1_rad = phi + theta_omega
            omega2_rad = phi - theta_omega
            

            omega1_deg = (math.degrees(omega1_rad) + 180) % 360 
            omega2_deg = (math.degrees(omega2_rad) + 180) % 360 

            if abs(omega1_deg - omega2_deg) > 1e-9:
                solutions.extend([omega1_deg, omega2_deg])
            else:
                solutions.append(omega1_deg)
        # 计算每个解与 360° 的差值（考虑角度的周期性）找出靠近外侧的解
        closest_solution = min(solutions, key=lambda s: min(abs(s - 360), abs(s)))
        # 2. 将角度转换到 [-180, 180] 的范围
        if closest_solution > 180:
            converted_solution = closest_solution - 360
        else:
            converted_solution = closest_solution
      #  print("解：" + str(converted_solution))
        return converted_solution
    
    def move_to(self, x , y, z, rx, ry, rz):
        # 转换到目标
        p_transformed = self._apply_transformation(self.pT, x, y, z, rx, ry, rz)
        all_motor_angles = []  # 存储所有电机的所有有效解
        for i in range(6):
            solution = self._solve_omega(self.aT[i],p_transformed[i], self.CosrT[i],self.SinrT[i])
            if not solution:
                return None
            all_motor_angles.append(solution)  # 存储所有解
        # 添加此行：将计算结果赋值给类属性all_angles
        self.all_angles = all_motor_angles
        return all_motor_angles, p_transformed  # 返回所有解

    # 求解B点坐标用于绘制
    def calculate_all_B_points(self, p_transformed):
        """计算所有解对应的B点位置"""
        all_B_points = []  # 每个电机的所有B点
        if self.all_angles is None:
            return all_B_points
        
        for i in range(6):
            C = self.aT[i]  # 固定锚点
            theta = self.rT[i]  # 电机摆放角度
            motor_B_points = []  # 该电机的所有B点
        
            # 为每个角度解计算B点
            # 注意：如果每个电机只有一个解，这里需要用列表包裹（因为原代码中solve_omega返回单个值）
            for omega in [self.all_angles[i]]:  # 修正：将单个值转为列表遍历
                theta_rad = math.radians(theta)
                omega_rad = math.radians(omega)
            
                # B点相对于C点的位置
                B_rel_x = self.La * math.cos(theta_rad) * math.cos(omega_rad)
                B_rel_y = self.La * math.sin(theta_rad) * math.cos(omega_rad)
                B_rel_z = -self.La * math.sin(omega_rad)
            
                # 转换到世界坐标系
                B = [
                    C[0] + B_rel_x,
                    C[1] + B_rel_y,
                    C[2] + B_rel_z
                ]
                motor_B_points.append(B)
        
            all_B_points.append(np.array(motor_B_points))
        
        return all_B_points

    # 此处用于正解
    # 求解摆臂位置
    # 修正后的 calculate_all_B_points_correct 函数
    def calculate_all_B_points_correct(self, motor_angles):
        """正解辅助：根据电机角度计算所有B点坐标（修正版）"""
        all_B_points = []
        if motor_angles is None:
            return all_B_points
    
        # 确保 motor_angles 是 NumPy 数组，方便索引
        motor_angles = np.array(motor_angles)
    
        for i in range(6):
            omega_deg = motor_angles[i]
            omega_rad = math.radians(omega_deg)
        
            # B点相对于固定锚点 aT[i] 的位置
            B_rel_x = self.La * self.CosrT[i] * math.cos(omega_rad)
            B_rel_y = self.La * self.SinrT[i] * math.cos(omega_rad)
            B_rel_z = -self.La * math.sin(omega_rad)
        
            # 转换到世界坐标系
            B_x = self.aT[i][0] + B_rel_x
            B_y = self.aT[i][1] + B_rel_y
            B_z = self.aT[i][2] + B_rel_z
        
            # 直接将计算出的点坐标添加到列表中
            all_B_points.append([B_x, B_y, B_z])
        
        # 转换为 NumPy 数组，此时形状应为 (6, 3)
        return np.array(all_B_points)    
    @staticmethod
    def rotation_to_euler(rotation_matrix):
        """旋转矩阵→欧拉角（XYZ顺序，弧度）"""
        r = Rotation.from_matrix(rotation_matrix)
        return r.as_euler('xyz')  # 返回(rx, ry, rz)弧度
    def estimate_pose_with_6_points(self, B_points):
        """
        正解核心：根据6个B点求目标位姿（X/Y/Z/Rx/Ry/Rz）
        参数:
            B_points: 6个B点坐标，shape=(6,3)
        返回:
            tuple: (x, y, z, rx, ry, rz)，单位：mm（位置）、度（姿态）
        """
        # 输入校验
        B_points = np.array(B_points)
        if B_points.shape != (6, 3):
            raise ValueError(f"B_points必须是(6,3)的数组，当前形状：{B_points.shape}")

        def residuals(x, A, P, L):
            """最小二乘残差函数（优化目标：使||B - (R·p + T)||² = L²）"""
            r = x[:3]  # 旋转向量（用于转换为旋转矩阵）
            T = x[3:].reshape(-1, 1)  # 平移向量
            
            # 旋转向量→旋转矩阵
            rotation_matrix = Rotation.from_rotvec(r).as_matrix()
            
            # 计算每个点的残差：(B_i - (R·p_i + T))的平方和 - L²
            errors = []
            for a, p in zip(A, P):
                p_transformed = rotation_matrix @ p.reshape(-1, 1) + T
                dist_sq = np.sum((a.reshape(-1, 1) - p_transformed) ** 2)
                errors.append(dist_sq - L ** 2)
            return np.array(errors)

        # 优化初始猜测（无旋转、无平移）
        x0 = np.array([0, 0, 0, 0, 0, self.Lb-self.La/2])
        
      # 运行最小二乘优化，并增加迭代次数和调整收敛 tolerance
        result = least_squares(
            residuals, x0,
            args=(B_points, self.pT, self.Lb),
            method='trf',
            max_nfev=10000,  # 增加最大函数评估次数
            xtol=1e-8,       # 降低收敛 tolerance，让优化器更“严格”
            gtol=1e-4
        )

        if not result.success:
            raise RuntimeError(f"位姿优化失败：{result.message}")

        # 解析优化结果
        optimal_rotation_vec = result.x[:3]  # 旋转向量
        optimal_translation = result.x[3:]   # 平移向量（x, y, z）
        
        # 旋转向量→旋转矩阵→欧拉角（弧度转角度）
        rotation_matrix = Rotation.from_rotvec(optimal_rotation_vec).as_matrix()
        rx_rad, ry_rad, rz_rad = self.rotation_to_euler(rotation_matrix)
        rx_deg = math.degrees(rx_rad)
        ry_deg = math.degrees(ry_rad)
        rz_deg = math.degrees(rz_rad)

        # 整理输出（位置+姿态）
        x, y, z = optimal_translation
        return [x, y, z, rx_deg, ry_deg, rz_deg]
    def forward_kinematics(self, motor_angles):
        """
        统一正解接口：输入电机角度，输出目标位姿（X/Y/Z/Rx/Ry/Rz）
        参数:
            motor_angles: 6个电机的角度（单位：度），list或np.array
        返回:
            tuple: (x, y, z, rx, ry, rz)，单位：mm（位置）、度（姿态）
        """
        # 1. 根据电机角度计算B点
        B_points = self.calculate_all_B_points_correct(motor_angles)
        # 2. 根据B点优化求解位姿
        return self.estimate_pose_with_6_points(B_points)



def transform_points(initial_point, rotation_angle1, rotation_angle2):
    point2 = np.array([initial_point[0], -initial_point[1], initial_point[2]])

    R1 = t3d.euler.euler2mat(0, 0, math.radians(rotation_angle1), axes='sxyz')
    R2 = t3d.euler.euler2mat(0, 0, math.radians(rotation_angle2), axes='sxyz')

    point3 = R1 @ initial_point
    point4 = R1 @ point2
    point5 = R2 @ initial_point
    point6 = R2 @ point2

    return np.vstack((initial_point, point2, point3, point4, point5, point6))


class RobotVisualizer:
    """机器人可视化界面类"""
    def __init__(self, root):
        self.root = root
        self.root.title("6自由度机器人可视化 - 显示所有解")
        self.root.geometry("1200x800")
        
        # 机器人参数
        self.a1T = np.array([240.0, -20.0, 0.0])
        self.p1T = np.array([50.0, -20.0, 0.0])
        self.LA = 120.0
        self.LB = 500.0
        self.rT = np.array([0.0, 0.0, 120.0, 120.0, 240.0, 240.0])
        
        # 生成锚点
        self.aT = transform_points(self.a1T, self.rT[2], self.rT[4])
        self.pT = transform_points(self.p1T, self.rT[2], self.rT[4])
        
        # 创建机器人实例
        self.robot = RSS6Robot(
            self.aT, self.pT, self.rT, self.LA, self.LB
        )
        
        # 初始位姿参数
        self.x = tk.DoubleVar(value=0)
        self.y = tk.DoubleVar(value=0)
        self.z = tk.DoubleVar(value=500)
        self.rx = tk.DoubleVar(value=0)
        self.ry = tk.DoubleVar(value=0)
        self.rz = tk.DoubleVar(value=0)
        
        # 创建UI
        self.create_widgets()
        
        # 初始绘制
        self.update_visualization()
    
    def create_widgets(self):
        """创建界面组件"""

        # 定义支持减号的字体（根据系统调整，确保存在）
        self.default_font = ("Microsoft YaHei", 9)  # 或 ("Arial Unicode MS", 9)

        # 左侧控制面板
        control_frame = ttk.LabelFrame(self.root, text="位姿控制")
        control_frame.pack(side=tk.LEFT, padx=10, pady=10, fill=tk.Y)
        
        # 参数控制滑块
        params = [
            ("X坐标", self.x, -500, 500, 1),
            ("Y坐标", self.y, -500, 500, 1),
            ("Z坐标", self.z, -50, 1200, 1),
            ("X旋转", self.rx, -30, 30, 1),
            ("Y旋转", self.ry, -30, 30, 1),
            ("Z旋转", self.rz, -30, 30, 1)
        ]
        
        for name, var, min_val, max_val, step in params:
            frame = ttk.Frame(control_frame)
            frame.pack(fill=tk.X, padx=5, pady=5)
    
            ttk.Label(frame, text=name, width=10).pack(side=tk.LEFT)
    
            slider = ttk.Scale(
                frame, from_=min_val, to=max_val, variable=var,
                orient=tk.HORIZONTAL, length=200, command=lambda _: self.update_visualization()
            )
            slider.pack(side=tk.LEFT, padx=5)
    
            entry = ttk.Entry(frame, textvariable=var, width=10)
            entry.pack(side=tk.LEFT, padx=5)
            entry.bind("<FocusOut>", lambda _: self.update_visualization())
        
        # 重置按钮
        reset_btn = ttk.Button(
            control_frame, text="重置", 
            command=self.reset_pose
        )
        reset_btn.pack(pady=20)
        
        # 右侧3D可视化区域
        viz_frame = ttk.Frame(self.root)
        viz_frame.pack(side=tk.RIGHT, padx=10, pady=10, fill=tk.BOTH, expand=True)
        
        # 创建Matplotlib图形
        self.fig = plt.Figure(figsize=(8, 6), dpi=100)
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.canvas = FigureCanvasTkAgg(self.fig, master=viz_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        # 电机角度显示区域
        self.angle_labels = []
        angles_frame = ttk.LabelFrame(viz_frame, text="电机所有解角度")
        angles_frame.pack(fill=tk.X, padx=5, pady=5)
        
        for i in range(6):
            lbl = ttk.Label(angles_frame, text=f"电机 {i+1}: --.-°")
            lbl.grid(row=i//3, column=i%3, padx=20, pady=5, sticky=tk.W)
            self.angle_labels.append(lbl)
                # 设置坐标轴范围
        self.ax.set_xlim(-300,300)
        self.ax.set_ylim(-300,300)
        self.ax.set_zlim(0,600)
    
    def reset_pose(self):
        """重置位姿到初始值"""
        self.x.set(0)
        self.y.set(0)
        self.z.set(500)
        self.rx.set(0)
        self.ry.set(0)
        self.rz.set(0)
        self.update_visualization()
    
    def update_visualization(self):
        """更新可视化内容，显示所有解和六边形面"""
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()
        zlim = self.ax.get_zlim()
        # 清除当前绘图
        self.ax.clear()
        # 获取当前位姿参数
        x = self.x.get()
        y = self.y.get()
        z = self.z.get()
        rx = self.rx.get()
        ry = self.ry.get()
        rz = self.rz.get()
        
        # 计算所有电机角度和解变换后的移动锚点
        result = self.robot.move_to(x, y, z, rx, ry, rz)

        # 不可达时没有带label的元素，不生成图例
        if result is None:
            self.ax.set_title("目标位姿不可达")
            for lbl in self.angle_labels:
                lbl.config(text="不可达")
        else:
            all_motor_angles, p_transformed = result
            all_B_points = self.robot.calculate_all_B_points(p_transformed)  # 获取所有B点
 
            print(30*"=")
            print("目标坐标：")
            print(f"POS: X={x:.4f}, Y={y:.4f}, Z={z:.4f}, RX={rx:.4f}, RY={ry:.4f}, RZ={rz:.4f}")
    
            # 将当前的x, y, z作为正解的初始猜测，加速收敛
            pos = self.robot.forward_kinematics(all_motor_angles)
    
            print("正解坐标：")
            print(f"POS: X={pos[0]:.4f}, Y={pos[1]:.4f}, Z={pos[2]:.4f}, RX={pos[3]:.4f}, RY={pos[4]:.4f}, RZ={pos[5]:.4f}")
            print(30*"=")
           # 修改电机角度显示部分
            for i, angle in enumerate(all_motor_angles):  # 变量名从angles改为angle更准确
                angle_str = f"{angle:.1f}°"  # 直接格式化单个角度
                self.angle_labels[i].config(text=f"电机 {i+1}: {angle_str}")
            
            # 绘制固定锚点 (aT) 六边形面
            a_hex = Poly3DCollection([self.aT], alpha=0.3, color='red')
            self.ax.add_collection3d(a_hex)
            
            # 绘制固定锚点 (aT) 顶点
            self.ax.scatter(
                self.aT[:, 0], self.aT[:, 1], self.aT[:, 2],
                c='red', s=100, marker='o', label='Base (aT)'
            )
            
            # 绘制移动锚点 (pT) 六边形面
            p_hex = Poly3DCollection([p_transformed], alpha=0.3, color='blue')
            self.ax.add_collection3d(p_hex)
            
            # 绘制移动锚点 (pT) 顶点
            self.ax.scatter(
                p_transformed[:, 0], p_transformed[:, 1], p_transformed[:, 2],
                c='blue', s=100, marker='o', label='Move (pT)'
            )
            
            # 为每个电机准备不同的颜色
            colors = ['r', 'g', 'b', 'c', 'm', 'y']
            
            # 绘制所有B点和连杆
            for i in range(6):
                a_point = self.aT[i]
                p_point = p_transformed[i]
                
                # 绘制该电机的所有B点和解
                for idx, b_point in enumerate(all_B_points[i]):
                    # 绘制B点
                    self.ax.scatter(
                        b_point[0], b_point[1], b_point[2],
                        c=colors[i], s=80, marker='o', alpha=0.7
                    )
                    
                    # 绘制aT到B点的连杆
                    self.ax.plot(
                        [a_point[0], b_point[0]],
                        [a_point[1], b_point[1]],
                        [a_point[2], b_point[2]],
                        f'{colors[i]}-', alpha=0.5
                    )
                    
                    # 绘制B点到pT的连杆
                    self.ax.plot(
                        [b_point[0], p_point[0]],
                        [b_point[1], p_point[1]],
                        [b_point[2], p_point[2]],
                        f'{colors[i]}--', alpha=0.5
                    )
            
            self.ax.set_title(f"POS: X={x:.1f}, Y={y:.1f}, Z={z:.1f}, RX={rx:.1f}, RY={ry:.1f}, RZ={rz:.1f}")
            self.ax.legend()
        # 设置坐标轴
        self.ax.set_xlabel('X')
        self.ax.set_ylabel('Y')
        self.ax.set_zlabel('Z')
        
        # 设置坐标轴范围
        self.ax.set_xlim(xlim)
        self.ax.set_ylim(ylim)
        self.ax.set_zlim(zlim)
        
     
        self.fig.tight_layout()
        self.canvas.draw()


if __name__ == '__main__':
    root = tk.Tk()
    app = RobotVisualizer(root)
    root.mainloop()