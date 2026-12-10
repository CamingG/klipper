# Klipper N 维运动框架设计（RFC）

**状态**：设计稿，未实现。

**核心目标只有一个**：把轨迹规划的基本单位从三维点变成 **N 维向量**，从而支持
真正的多轴 TCP 联动（串联五轴 XYZAB，或 6-RSS 的完整位姿 XYZ+roll/pitch/yaw = 6 维）。
其余都是这个核心的外围：
- **辅助轴**（双 X 龙门、Z2 叠加等）是 `coord → 电机位置` 映射层的事，**不增加规划维度**。
  双 X 是两个电机映射同一个逻辑轴 X，由运动学内部同步；只有真正独立运动的轴才占一维。
- **6-RSS 的 6 个电机不是 6 个规划轴**：它们是 6 维位姿经 IK 耦合映射出的输出。
  规划层是 6 维位姿向量，运动学层才把它转成 6 个电机角（与串联机床"一轴一电机"不同）。
- **运动学可插拔**是接口层的事，让不同机器能复用同一个 N 维规划核心。

**动机**：现有 `struct coord` 只有 x/y/z，`Move.move_d` 只算三维位移，`junction` 点积只算 xyz，
`trapq_append` 只传三对 start/axes。所以 `RSS6_POSE` 只能做全局姿态。
要达到 Marlin 级五轴 TCP，必须让 N 维向量贯穿这三处。

---

## 0. 什么必须改，什么不用改

**必须改（规划核心，三处）**：

```
位移长度  move_d = ||axes_d||      当前 sqrt(dx²+dy²+dz²) → N 维范数
拐角速度  junction = 向量点积      当前只用 axes_r[0..2] → N 维
梯形曲线  一条曲线插值所有分量     当前 trapq 只传 3 对 → N 对
```

这三处改通，五轴联动向量规划就成立。

**不用改 / 后改（外围）**：

- 双 X、双 Z 冗余：运动学层把多个电机映射到同一逻辑轴，规划核心无感。
- rotation_distance / units_in_radians：电机单位换算，与规划维度无关。
- `force_move` / `manual_stepper` / `extruder` 的 trapq 调用：保留 3 维 wrapper，不用立即迁。
- 具体运动学实现：按需逐个迁到新接口。

## 1. 设计目标

1. **N 维联合规划**：一次 G1 的位移长度、速度、加速度、拐角 junction 都按 N 维向量算。
2. **运动学可插拔**：每种机器实现统一接口，配置里选一个，规划核心不感知具体机器。
3. **兼容现有配置**：已有 Cartesian / CoreXY / Delta / rss6 配置不改或最小改动即可运行。
4. **保留 Klipper 架构**：主机/MCU 分离、Python extras、网络控制、`rjmodule` 全部保留。

## 2. 坐标模型

- 引入编译期常量 `NDIM`（默认 6，覆盖 6-RSS 完整位姿 XYZ+roll/pitch/yaw；串联五轴取 5；留余量可取 9），所有坐标向量用 `double axis[NDIM]`。
- **N 与维数无关**：核心三处（范数、点积、trapq 插值）对任意 NDIM 成立，5 和 6 是同一套代码，只是常量和轴定义不同。
- 6-RSS 映射：`coord = [X, Y, Z, roll, pitch, yaw]`（6 维）→ 运动学 `calc_position(coord)` 经 IK 输出 6 个摆臂角 θ1..θ6。P5 阶段把 `RSS6_POSE` 的全局姿态改为从 coord 的 3 个旋转分量读取，实现姿态随路径连续插补。
- 旋转轴量纲：roll/pitch/yaw 进入规划前需折算到等效量纲（度→mm 的"虚拟半径"），6-RSS 中旋转直接影响杆长，折算系数需按机构灵敏度标定，不能照搬串联机床取值。
- **逻辑轴 vs 物理电机**：
  - 逻辑轴 = 规划空间的 N 维坐标（G-code 的 XYZAB…），每个有名字、单位（mm 或度）、限位。
  - 物理电机 = 实际 stepper，由运动学把 N 维坐标映射到各电机位置。
  - 冗余（双 X、双 Z）是多个电机映射到同一逻辑轴，由运动学内部处理同步，**不占规划维度**。
- 单位：旋转轴用度（与 G-code 一致），进入规划前按 `AXISn_ROTATES` 折算到等效行程，
  使联合速度有可比量纲。折算系数可配置（度 → mm 的"虚拟半径"）。

## 3. C 层改造点（核心，风险最高）

| 文件 | 改动 |
| --- | --- |
| `chelper/trapq.h` | `struct coord` → `double axis[NDIM]`；`struct move` 的 start_pos/axes_r 同步；`struct pull_move` 扩展 |
| `chelper/trapq.c` | `move_get_coord()` 按 NDIM 循环；`trapq_append()` 收 N 维数组；`trapq_set_position()` / `copy_pull_move()` 扩展 |
| `chelper/itersolve.c` | `calc_position_cb` 接口不变，仍返回单电机标量；但传入的 move 携带 N 维 coord |
| `chelper/__init__.py` | CFFI 声明改用数组指针；提供 `trapq_append_nd()` 新入口，保留旧 3 维 wrapper 兼容 |

**兼容策略**：保留 `trapq_append()` 的 3 维签名作为 wrapper，新增 `trapq_append_nd()`。
存量 extras（force_move / manual_stepper / extruder）继续走 wrapper，无需立即改。

## 4. Python 层改造点

| 文件 | 改动 |
| --- | --- |
| `gcode.py` | `Coord` 从 `(x,y,z,e)` 扩展为按 `axis_map` 命名的 N 元组 |
| `toolhead.py` | `Move` 的 `axes_d/axes_r` 用 N 维；`move_d = ||axes_d||`（N 维范数）；junction 点积 N 维；`trapq_append_nd` |
| `kinematics/` | 新增 `base.py` 定义运动学接口；每个运动学实现 `calc_position(coord) -> {motor: pos}` 与 `get_axes()` |
| 新 `axis_config.py` | 解析 `AXISn_NAME / ROTATES / SCALE / LIMIT`，构建全局 axis_map，供 gcode/toolhead/kinematics 共用 |

## 5. 运动学插件接口

```python
class BaseKinematics:
    def get_axes(self):
        # 返回逻辑轴列表 [{'name':'X','rotates':False,'scale':1.0,'min':..,'max':..}, ...]
    def calc_position(self, coord):
        # coord: N 维逻辑坐标 -> {motor_name: scalar_position}
        # 标量即 itersolve 的 stepper position（弧度或 mm，由 rotation_distance 决定）
    def calc_cartesian(self, motor_positions):
        # 反向：电机位置 -> N 维逻辑坐标（用于当前位置报告）
    def check_move(self, move):
        # 可达性检查
```

配置示例（目标形态）：

```ini
[motion]
axes: X Y Z Z2 A B
axis.Z2.rotates: false
axis.A.rotates: true
axis.B.rotates: true
kinematics: gantry_zyz2ab      # 插件名

[kinematics_gantry_zyz2ab]
dual_x: X1, X2                 # 双 X 同步电机
z2_mode: stacked               # 叠加 Z2
tcp_frame: tool                # TCP 在工具头
```

## 6. 分阶段路线（核心优先，外围靠后）

| 阶段 | 内容 | 可验证产出 |
| --- | --- | --- |
| P0 | 本文 + 接口冻结；补全三维写死点清单 | 设计评审通过 |
| P1 | **核心三处**：C 层 coord/trapq 改 N 维（保留 3 维 wrapper），Python 层 Move 的 move_d 改 N 维范数、junction 改 N 维点积 | 纯 Python 单测：N 维 move_d / junction 正确；旧 3 维配置回归通过 |
| P2 | axis_config + gcode Coord 扩展，G1 支持 ABC 参数 | `G1 X10 A5` 进入 N 维 move，梯形曲线同时插值五分量 |
| P3 | base.py 运动学接口 + 迁一个联动运动学（先做 XYZAB 五轴） | 离线仿真验证五轴联动轨迹；实机低速 |
| P4（外围） | 双 X / Z2 冗余轴映射：`coord → 多电机` 同步，不增加规划维度 | 龙门/双 Z 实机同步 |
| P5（外围） | 其余官方运动学逐个迁到新接口；6-RSS 姿态接入 N 维轴替代 RSS6_POSE | 姿态随路径连续插补 |

**P1–P3 是"五轴联动向量规划"本身；P4–P5 是辅助轴和运动学扩展。前者通了，后者都是映射层工作量。**

## 7. 风险与对策

- **与上游分叉**：所有改动集中在 fork，定期从 upstream 合并需解决冲突。对策：尽量以"新增文件 + wrapper"方式改，减少就地修改行数。
- **无本机 gcc**：C 改动无法本地编译验证。对策：pycparser 语法校验 + CFFI cdef 校验 + 树莓派首次启动看编译日志（这是既有流程）。
- **性能**：N 维范数每 move 多几次乘加，可忽略；`move_get_coord` 循环 NDIM 次，需实测 step 生成速率。
- **单位量纲**：旋转轴折算系数选错会导致联动速度失真。对策：默认按工具半径折算，可配置，仿真核对。

## 8. 当前进度

P0（本文）。等待评审后进入 P1。
