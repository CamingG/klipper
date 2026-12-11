# 6-RSS 并联机器人运动学移植说明

把 2024 年的 `CamingG/6-RSS-Robot`（`RSS/RSSCaculate.cs`）移植为 Klipper 的新运动学 `kinematics: rss6`，用于 M8P V2.0 + 树莓派/CM4 桌面自动化控制终端。

## 1. 文件清单

| 文件 | 作用 |
| --- | --- |
| `klippy/kinematics/rss_math.py` | 纯 Python 逆解/正解，无外部依赖 |
| `klippy/kinematics/rss6.py` | Klipper 运动学类：配置解析、六个 stepper、RSS6_POSE/STATUS/CALC、可达性检查 |
| `klippy/kinematics/rss6_selftest.py` | 独立自检脚本（不需要 Klipper 运行时） |
| `klippy/kinematics/rss6_crosscheck.py` | C 层公式逐行转写与 Python 参考的一致性校验 |
| `klippy/chelper/kin_rss6.c` | C 层 itersolve 回调，每步由 C 计算摆臂电机角（弧度） |
| `klippy/chelper/__init__.py` | 加入 `kin_rss6.c` 源文件与 `defs_kin_rss6` CFFI 声明 |
| `config/example-rss6.cfg` | M8P V2.0 六电机配置示例（引脚取自 Marlin 的 V2.0 引脚表） |
| `tools/rss6_simulator.html` | 离线自包含可视化模拟器：可调参数、IK/FK 双向、杆长闭合实时显示 |

## 2. 坐标系约定

Klipper 的 `struct coord` 只有 x/y/z，因此做了如下映射：

- `G1 X/Y/Z` → 动平台平移 `(px, py, pz)`，单位 mm。
- `roll / pitch / yaw` → 动平台姿态，单位度，通过 `RSS6_POSE` 设置。
- 旋转矩阵与原 C# 一致：`Sr = Rz(yaw) · Ry(pitch) · Rx(roll)`。
- C 层每个 stepper 的 `calc_position()` 返回该腿摆臂电机的**弧度角**；因此 `rotation_distance` 对每个电机是「每转多少弧度」，直驱时为 `2π ≈ 6.2831853`。

## 3. 逆解：照搬 C# 并修复偶数腿 bug

基于 `RSSCaculate.cs` 的 `GetMotorRotation()`（第 173-253 行），修掉两处问题后移植。每条腿：

```
ac   = C[i] - A[i]
fyy  = -fy (腿 0/2/4) 或 +fy (腿 1/3/5)     # 带符号偏置
w    = (Lbc² - Lab² - |ac|²)/2 + A·ac
       - rx·nx·cos(s0) + fyy·nx·sin(s0)
       - rx·ny·sin(s0) - fyy·ny·cos(s0) - hz·nz
a    = -nz·Lab,   b = (nx·cos(s0) + ny·sin(s0))·Lab
ω    = asin( w / √(a²+b²) ) - atan(b/a)
```

**两个关键点，都加了代码注释警告：**

1. C# 用的是 `Math.Atan(b/a)`，**不是 `Math.Atan2(b,a)`**。当 `a < 0` 时两者相差 180°。曾误改成 `atan2`，导致全部电机角与旧软件差 180°；已改回。
2. C# 算 A 点用带符号的 `fyy`，但 w 补偿项固定写 `+fy`。偶数腿（`fyy = -fy`）因此残留 `2fy·(nx·sin s0 − ny·cos s0)` 闭合误差，偏心位姿约 20 mm。**本实现已把补偿项改成 `fyy`**，中心位姿角度不变、奇数腿不变，偏心位姿偶数腿角度最多变约 9°，杆长闭合误差归零。

正解 `cartesian_from_angles()` 用阻尼 Gauss-Newton 反解同一套 IK（`initial` 作为种子）。

### 六角反馈 → 完整位姿（6-DOF 正解）

若六个电机都带角度反馈（编码器/闭环驱动），六个实测角来自同一个真实位姿，**自洽**，因此可同时满足六个杆长约束，唯一反解出 `XYZ + roll/pitch/yaw`：

```
未知量 q = [px, py, pz, roll, pitch, yaw]
残差   r_i(q) = |C_i(q) - B_i(ω_i)| - Lbc     (i = 0..5, 单位 mm)
```

用 Levenberg-Marquardt 求解，多初始点避免局部极小。已在 `tools/rss6_simulator.html` 的「六角 → 位姿」模式实现并验证：

- 五个测试位姿（中心/偏心/带姿态）位置误差 `< 4e-8 mm`、姿态误差 `< 3e-8 °`、杆长残差 RMS `< 3e-9 mm`；
- 杆长约束的 6×6 Jacobian 在正常工作位姿**满秩**，所以解唯一；
- 每个电机 ±0.02° 的反馈噪声 → 位姿误差约 `0.15 mm` / `0.011°`。

这也说明 Klipper 侧 `struct coord` 只有三分量是**信息损失**：现有 `rss6.calc_position()` 固定姿态只解 XYZ。若接入实际角度反馈要做闭环位姿估计，应把姿态也纳入状态，用同一套 LM 从六角反解完整位姿。

校验结果：C# 参考值 z=300 → 六角均 1.328°、z=250 → 19.635°，中心位姿精确一致；五个测试位姿（含偏心、带姿态）杆长闭合误差均 <1e-13 mm；C/Python 500 组随机姿态差异 <1e-15 rad。

## 4. 实机注意点

1. **先对齐旧软件**：用 `RSS6_CALC X=0 Y=0 Z=300` 核对六个角度是否仍是 ~1.33°（中心位姿修正后与旧软件一致），再上电。
2. **偏心位姿偶数腿角度与旧软件不同**：这是修复 20 mm 残差的必然结果，物理上更准确。若实机按旧软件角度标定了零位，需要重新标定偶数腿。
3. **动平台偏置 `Fy`**：原 C# 在算 `C[i]` 时用了小写 `fy` 而非大写 `Fy`。默认值同为 30 所以无差别；若实机两个偏置不同，需要确认该用哪个。当前保留原版行为。
4. **铰链配对**：`p0`/`s0` 默认都是 `0,0,120,120,240,240`。若实际是交叉布置，分别改 `base_angles` / `platform_angles`。
5. **虚拟回零**：`home_*` 需先手动把平台放到该位置再 `G28`。

## 5. 自检

```bash
cd klipper-mine/klippy/kinematics
python3 rss6_selftest.py
```

检查：可达性区间、IK→FK 闭环、六腿杆长闭合。C 层与 Python 层公式做过 300 组随机姿态比对，最大差异 < 4e-15 rad。

### 可视化验证：`tools/rss6_simulator.html`

浏览器直接打开，无需联网/依赖。三个模式：

- **IK（位置 → 电机）**：拖动 roll/pitch/yaw/px/py/pz，实时看六个电机角与机构姿态。
- **FK6（六角 → 位姿）**：拖动六个电机反馈角，同时反解 `XYZ + roll/pitch/yaw`。用于模拟实际编码器/闭环反馈下的位姿估计。六个角来自同一位姿时杆长完全闭合；单独改一个角会解出新的位姿（姿态随之变化），不会报异常。
- **FK（3腿 → 位置）**：固定姿态下只有 3 个平移自由度，6 个电机角并不独立。**a / c / e 可拖动**作为驱动，**b / d / f 由机构约束自动求出（只读）**。用于理解固定姿态时的机构约束。
- **几何参数**：`rx/hz/fy/Lab/Lbc/Rx/Hz/p0[0..5]/s0[0..5]` 全部可改，改完 HUD 里的参考值校验会提示是否仍适用。
- **HUD**：每腿电机角 + 杆长误差；绿色 `● 闭合` 表示六腿都闭合。
- **预设**：中心 z=300、中心 z=250、偏心 x=150、带姿态偏心、回零位，另有动画演示。
- 鼠标：拖拽旋转、滚轮缩放、右键平移。手机：单指旋转、双指捏合缩放 + 平移；窄屏自动切换为全屏画布 + 底部可收起控制面板（右下角「控制面板」按钮）。
- FK 求解器会尝试多个初始种子并选残差最小的解，避免从不可达种子掉进错误分支。

该页面的 JS 数学与 Python 实现逐值比对过：5 个位姿 × 6 个电机角在 10 位小数上一致；杆长闭合残差 `5.68e-14 mm`，IK→FK→IK 误差 0 mm。FK 从 3 个不同种子（含不可达种子）均能收敛到位姿，误差 < 1e-8 mm。6-DOF FK6 见上节数据。HUD 内置 C# 参考值校验（z=300 → 1.328°、z=250 → 19.635°）。

## 5b. Klipper 实现正确性核对

模拟器准不代表 Klipper 里一定准（两套独立实现）。逐项核对结果：

| 检查项 | 结果 |
| --- | --- |
| C `calc_position()` 逐行转写 vs Python `motor_angles()` | 6 位姿 × 6 腿最大差 `2.8e-16 rad` |
| C `rss6_rotate()` vs `Rz·Ry·Rx` 矩阵链 | 100 组随机姿态最大差 `2.8e-14` |
| `rotation_distance=2π` → 1 位置单位 = 1 弧度 | 步进换算正确（`0.02317 rad → 11.8 步`） |
| `chelper/__init__.py` CFFI 声明 vs C 函数签名 | 参数个数/顺序一致 |
| Python 模块 `py_compile` | 通过 |
| `set_position` / `clear_homing_state` / `get_status` 约定 | 与 `delta.py` 写法一致 |
| **C 文件真实 gcc 编译** | **尚未做**（开发机无 gcc，WSL 被安全策略拦截） |

`rss6_crosscheck.py` 把 C 文件的算术逐行转写成 Python 再与参考解比对，可在任意有 Python 的机器上复跑。它验证的是"**C 按所写内容编译后行为正确**"，不能替代真实编译。

**结论**：数学与 Klipper 集成约定层面均已核对通过。唯一未覆盖的是 C 文件的真实编译——首次在树莓派启动、触发 `c_helper.so` 重编时，仍需确认编译日志无报错。实机方向/零位/摆臂初相等物理标定问题不在数学验证范围内。

## 6. 部署到树莓派

1. 同步代码（热点 `pipipipi` / `192.168.55.1`，SSH `pi/pi`）：
   ```bash
   cd ~/klipper && git pull origin develop
   ```
2. 首次启动会自动重编译 `c_helper.so`（新增了 `kin_rss6.c`）；也可手动删除 `c_helper.so` 强制重编。
3. 配置 `[printer] kinematics: rss6`，复制 `config/example-rss6.cfg` 并按实机修改。
4. `FIRMWARE_RESTART`，检查日志中 `rss6: initialized pose=...`。

## 7. G-code 命令

| 命令 | 说明 |
| --- | --- |
| `RSS6_POSE ROLL=10 PITCH=5 YAW=20` | 设置动平台姿态（度）；保持电机物理位置不变，只重映射命令坐标 |
| `RSS6_STATUS` | 输出姿态、当前位置、六个电机角和可达性 |
| `RSS6_CALC X=0 Y=0 Z=300` | 只解算不运动，打印六个目标电机角 |

## 8. 实机初始化建议

1. 断电手动把六个摆臂放到已知姿态，`roll/pitch/yaw` 设为该姿态。
2. 先执行 `RSS6_CALC` 核对角度符号与方向，再低速度 `G1` 小幅移动。
3. 六个电机方向若不一致，用 `dir_pin: !PIN` 逐个翻转；`enable_pin` 极性同理。
4. `G28` 是虚拟回零：把平台手动放到 `home_x/home_y/home_z` 后执行，只声明坐标不产生运动。
5. 姿态改动（`RSS6_POSE`）会重新分配各电机的命令角；建议在静止、低速状态下进行。

## 9. 姿态联动（G1 XYA / G1 ABC）

**2026-12-11 新增**：姿态可作为虚拟 G-code 轴参与 G1 轨迹联动，姿态随路径连续变化并走 IK。

配置（默认关闭，不影响现有 `RSS6_POSE` 用法）：

```ini
[rss6]
kinematics: rss6
pose_axes: A B C            # 需要哪些姿态轴；A=roll B=pitch C=yaw，可只选部分
pose_axis_max_rate: 0       # 姿态轴最大角速度(度/s)，0=不限
```

启用后：
- `G1 X10 Y20 A5` — XYZ 平移的同时 roll 从当前值插值到 5°；
- `G1 A5 B3 C-2` — 原地调姿态，三轴联动；
- 一次最多三轴联动是应用约定，任意组合（XYA/XZB/ABC…）都支持。

实现原理（改动仅限 3 个文件，不碰通用内核）：
1. `rss6.py` 的 `RSS6PoseAxis` 是无物理电机的虚拟轴，注册为 `GCODE_AXIS`；G1 的 ABC 由
   toolhead 按与 XYZ 相同的时间基准写进各自的 trapq。
2. `kin_rss6.c` 的 `calc_position()` 在每个 step 时刻 `m->print_time + move_time` 采样姿态，
   代替全局姿态代入 IK。采样走**四元数 SLERP**（2026-12-11 升级）：从三段姿态 trapq 当前
   move 读出起止 RPY，转四元数做球面插值，再转回 RPY。进度 `u` 由梯形距离
   `move_get_distance` 归一得出，与 XYZ 的速度曲线一致；同时查 `moves` 和 `history`。
   相比早期欧拉角线性插值，SLERP 走最短路径、角速度均匀，多轴同时转姿态时不会忽快忽慢。
3. 未配置 `pose_axes` 时 trapq 指针为 NULL，`calc_position` 回退到全局 `RSS6_POSE`，行为不变。
4. 某姿态轴在当前段不转时采用**模态保持**（modal hold：取该轴最后完成角度），不会在纯 XYZ
   移动时把姿态弹回全局值。四元数约定与 `rss_math.Sr = Rz(yaw)·Ry(pitch)·Rx(roll)` 逐元素一致。

**注意**：姿态轴是度、XYZ 是 mm，N 维合成速度的准确标定依赖折算系数（虚拟半径），本期未做，
姿态轴速度用 `pose_axis_max_rate` 单独限幅兜底。首次实机务必低速验证。

验证：
- `tools/rss6_pose_traj_demo.py`（10 项：姿态连续、每点可达、杆长闭合、姿态确实影响电机角）。
- `tools/test_rss6_slerp.py`（35 项：四元数矩阵与 `rss_math` 一致、往返可逆、SLERP 测地线/
  角速度均匀/最短路径、端点闭合、IK 可达且电机角连续、trapq 分段 modal-hold 与进度对齐）。

## 10. 已知限制

- 姿态联动的 N 维合成速度未做量纲折算；姿态轴靠 `pose_axis_max_rate`/拐角限幅，非严格 TCP 速度。
- IK 的 `asin` 分支固定，跨越奇异位形时电机角可能出现分支跳变（姿态插值已改 SLERP，但这是
  IK 解本身的分量，两者不同）；`check_move()` 会拒绝不可达终点。SLERP 走最短弧，跨 ±180°
  姿态时比欧拉线性更稳，但仍需实机低速验证实际电机方向。
- 未接平台端限位开关，`home()` 是虚拟回零。
- C 文件尚未在本机 gcc 编译（Windows 无 gcc）；已通过 pycparser 语法校验（含新增函数）和与 Python 实现的一致性比对。首次在树莓派启动时请关注编译日志，尤其是 `rss6_stepper_set_pose_trapqs` 的符号解析。
