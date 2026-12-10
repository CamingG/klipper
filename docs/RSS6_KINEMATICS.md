# 6-RSS 并联机器人运动学移植说明

把 2024 年的 `CamingG/6-RSS-Robot`（`RSS/RSSCaculate.cs`）逆解移植为 Klipper 的新运动学 `kinematics: rss6`，用于 M8P V2.0 + 树莓派/CM4 桌面自动化控制终端。

## 1. 新增/修改文件

| 文件 | 作用 |
| --- | --- |
| `klippy/kinematics/rss_math.py` | 纯 Python 逆解/正解，无外部依赖，`original` / `geometric` 两种模式 |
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

## 3. `ik_mode` 模式差异（重要）

移植时发现原版 C# 的逆解存在一个几何不一致：

```csharp
w = (Lbc² - Lab² - |ac|²)/2 + A·ac
    - rx*nx*cos(s0) + fy*nx*sin(s0) - rx*ny*sin(s0) - fy*ny*cos(s0) - hz*nz;
```

而它的正解 `GetBpoint()` 使用 `B = A + Rz(s0)·Ry(ω)·(Lab,0,0)`，对应的闭合条件应是 `|C-B| = Lbc`，即 `w = (|ac|² + Lab² - Lbc²)/2ab2`（且 `asin` 取补角分支）。两者不一致，实测默认参数下 `z=300` 的逆解代入几何正解得到 `z≈-343`，杆长误差约 126 mm。

因此提供两种模式：

- **`original`（默认）**：逐字复刻 2024 年 C# 结果，用于和旧模拟器对齐。`calc_position()` 用数值反解同一个 IK，保证 G92 / 位置显示与步进指令一致。
- **`geometric`（实机推荐）**：按 `|C-B| = Lbc` 的几何闭合求解，`calc_position()` 是精确三球交会，正反闭环误差 < 1e-12 mm。

除非要复现旧仿真结果，实机请使用 `ik_mode: geometric`，并重新标定几何参数。

## 4. 自检

```bash
cd klipper-mine/klippy/kinematics
python3 rss6_selftest.py
```

输出包括：C# 已知值（z=300 → 六角均 181.328°）、两种模式的 IK→FK 闭环、`geometric` 模式杆长闭合、以及 `original` 模式故意保留的不闭合验证。

C 层与 Python 层公式已做 300 组随机姿态数值比对，最大差异 < 4e-15 rad。

## 5. 部署到树莓派

1. 把 `develop` 分支同步到树莓派（热点 `pipipipi` / `192.168.55.1`，SSH `pi/pi`）：
   ```bash
   cd ~/klipper && git pull origin develop
   ```
2. 首次启动 Klipper 时会自动重编译 `c_helper.so`（因为新增了 `kin_rss6.c`）。也可手动删除 `~/klipper/klippy/chelper/c_helper.so` 强制重编。
3. 配置 `[printer] kinematics: rss6`，复制 `config/example-rss6.cfg` 并按实机修改。
4. `FIRMWARE_RESTART`，检查日志中 `rss6: initialized ik_mode=...`。

## 6. G-code 命令

| 命令 | 说明 |
| --- | --- |
| `RSS6_POSE ROLL=10 PITCH=5 YAW=20` | 设置动平台姿态（度）；保持电机物理位置不变，只重映射命令坐标 |
| `RSS6_STATUS` | 输出姿态、当前位置、六个电机角和可达性 |
| `RSS6_CALC X=0 Y=0 Z=300` | 只解算不运动，打印六个目标电机角 |

## 7. 实机初始化建议

1. 断电手动把六个摆臂放到已知姿态，`ik_mode: geometric`，`roll/pitch/yaw` 设为该姿态。
2. 先执行 `RSS6_CALC` 核对角度符号与方向，再低速度 `G1` 小幅移动。
3. 六个电机方向若不一致，用 `dir_pin: !PIN` 逐个翻转；`enable_pin` 极性同理。
4. `G28` 是虚拟回零：把平台手动放到 `home_x/home_y/home_z` 后执行，只声明坐标不产生运动。
5. 姿态改动（`RSS6_POSE`）会重新分配各电机的命令角；建议在静止、低速状态下进行。

## 8. 已知限制

- 只支持 3 平移 + 3 姿态中的姿态作为全局状态；没有真正的六轴联动插补（Klipper `coord` 只有三分量）。
- `asin` 分支固定，跨越奇异位形时可能出现角度跳变；`check_move()` 会拒绝不可达终点和中点。
- 未接平台端限位开关，`home()` 是虚拟回零。
- `original` 模式不保证几何闭合，实机不应使用。
- C 文件尚未在本机 gcc 编译（Windows 无 gcc，树莓派当前离线）；已通过 pycparser 语法校验和与 Python 实现的一致性比对，首次在树莓派启动时请关注编译日志。
