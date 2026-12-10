# 6-RSS 并联机器人运动学移植说明

把 2024 年的 `CamingG/6-RSS-Robot`（`RSS/RSSCaculate.cs`）移植为 Klipper 的新运动学 `kinematics: rss6`，用于 M8P V2.0 + 树莓派/CM4 桌面自动化控制终端。

## 1. 文件清单

| 文件 | 作用 |
| --- | --- |
| `klippy/kinematics/rss_math.py` | 纯 Python 逆解/正解，无外部依赖 |
| `klippy/kinematics/rss6.py` | Klipper 运动学类：配置解析、六个 stepper、RSS6_POSE/STATUS/CALC、可达性检查 |
| `klippy/kinematics/rss6_selftest.py` | 独立自检脚本（不需要 Klipper 运行时） |
| `klippy/chelper/kin_rss6.c` | C 层 itersolve 回调，每步由 C 计算摆臂电机角（弧度） |
| `klippy/chelper/__init__.py` | 加入 `kin_rss6.c` 源文件与 `defs_kin_rss6` CFFI 声明 |
| `config/example-rss6.cfg` | M8P V2.0 六电机配置示例（引脚取自 Marlin 的 V2.0 引脚表） |

## 2. 坐标系约定

Klipper 的 `struct coord` 只有 x/y/z，因此做了如下映射：

- `G1 X/Y/Z` → 动平台平移 `(px, py, pz)`，单位 mm。
- `roll / pitch / yaw` → 动平台姿态，单位度，通过 `RSS6_POSE` 设置。
- 旋转矩阵与原 C# 一致：`Sr = Rz(yaw) · Ry(pitch) · Rx(roll)`。
- C 层每个 stepper 的 `calc_position()` 返回该腿摆臂电机的**弧度角**；因此 `rotation_distance` 对每个电机是「每转多少弧度」，直驱时为 `2π ≈ 6.2831853`。

## 3. 几何模型与逆解

每条腿的几何（i = 0..5）：

```
A[i] = Rz(p0[i]) · (rx, ±fy, hz)              静平台 shoulder 点
B[i] = A[i] + Rz(s0[i]) · Ry(ω[i]) · (Lab, 0, 0)   摆臂末端
C[i] = Sr · Rz(s0[i]) · (Rx, ±fy, Hz) + Sp     动平台铰链点
约束：|C[i] - B[i]| = Lbc
```

把约束展开成 `ab2·sin(ω + seta2) = (|ac|² + Lab² − Lbc²)/2`，其中

```
ac  = C - A,  a = -nz·Lab,  b = (nx·cos(s0) + ny·sin(s0))·Lab
ab2 = √(a²+b²),  seta2 = atan2(b, a)
```

于是 `ω = π − asin(w) − seta2`（取平台在静平台上方的装配分支）。

原版 C# 的 `GetMotorRotation()` 里 `w` 多了一个 `A·ac − rx·nx·cos(s0) + fy·nx·sin(s0) − … − hz·nz` 项，与它自己的 `GetBpoint()` 正解不闭合，已删除。正解改为精确三球交会（腿 0/2/4），取平台上方的根。

## 4. 待实机确认的疑点（重要）

1. **装配分支**：`asin` 与 `π − asin` 都满足杆长闭合，对应 elbow-up / elbow-down 两种构型。当前取 `π − asin`，实机需确认哪支与实际装配一致；若方向相反，可能要换成 `asin`。
2. **动平台偏置 `Fy`**：原 C# 在算 `C[i]` 时用了小写 `fy`（静平台偏置 30），而不是大写 `Fy`（动平台偏置 30）。默认值相同所以看不出来；如果实机两个偏置不等，需要确认该用哪个。当前代码保留了原版行为（用 `base_offset`）。
3. **铰链配对**：静平台角 `p0` 和动平台角 `s0` 默认都是 `0,0,120,120,240,240`。若实际是交叉布置，需要分别改 `base_angles` / `platform_angles`。
4. **角度零位与原点**：当前 `home_*` 是虚拟回零，需要先手动把平台放到该位置再 `G28`。

## 5. 自检

```bash
cd klipper-mine/klippy/kinematics
python3 rss6_selftest.py
```

检查：可达性区间、IK→FK 闭环、六腿杆长闭合。C 层与 Python 层公式做过 300 组随机姿态比对，最大差异 < 4e-15 rad。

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

## 9. 已知限制

- 只支持 3 平移 + 3 姿态中的姿态作为全局状态；没有真正的六轴联动插补（Klipper `coord` 只有三分量）。
- `asin` 分支固定，跨越奇异位形时可能出现角度跳变；`check_move()` 会拒绝不可达终点。
- 未接平台端限位开关，`home()` 是虚拟回零。
- C 文件尚未在本机 gcc 编译（Windows 无 gcc，树莓派当时离线）；已通过 pycparser 语法校验和与 Python 实现的一致性比对，首次在树莓派启动时请关注编译日志。
