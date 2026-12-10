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

## 3. 逆解：忠实复刻 C#

严格照搬 `RSSCaculate.cs` 的 `GetMotorRotation()`（第 173-253 行），没有做任何"改进"。每条腿：

```
ac = C[i] - A[i]
w  = (Lbc² - Lab² - |ac|²)/2 + A·ac
     - rx·nx·cos(s0) + fy·nx·sin(s0) - rx·ny·sin(s0) - fy·ny·cos(s0) - hz·nz
a  = -nz·Lab,   b = (nx·cos(s0) + ny·sin(s0))·Lab
ω  = asin( w / √(a²+b²) ) - atan(b/a)
```

**最关键的一点**：C# 用的是 `Math.Atan(b/a)`，**不是 `Math.Atan2(b,a)`**。当 `a < 0` 时两者相差 180°。曾经误改成 `atan2`，导致解出的电机角与旧软件全部差 180°；已改回 `atan(b/a)`，Python 和 C 层都加了注释警告。

正解 `cartesian_from_angles()` 用阻尼 Gauss-Newton 反解同一套 IK（`initial` 作为种子），因为原版解只是近似几何闭合，没有精确闭式正解。

校验结果：C# 参考值 z=300 → 六角均 1.328°、z=250 → 19.635°，本实现精确一致；对称位姿杆长闭合误差 <1e-13 mm；偏心位姿偶数腿有约 20 mm 残差，这是原版 `fy` 项本身的近似，属预期行为。

## 4. 实机注意点

1. **先对齐旧软件**：用 `RSS6_CALC X=0 Y=0 Z=300` 核对六个角度是否仍是 ~1.33°，确认与 2024 年那套模拟软件一致后再上电。
2. **偏心残差**：原版在远离中心的位姿下偶数腿杆长有 ~20 mm 误差。这是原软件的固有近似；若实机发现精度不够，需要重新推导严格闭合解（那时才考虑 `atan2` + 补角分支），但那属于新的算法开发，不是移植。
3. **动平台偏置 `Fy`**：原 C# 在算 `C[i]` 时用了小写 `fy` 而非大写 `Fy`。默认值同为 30 所以无差别；若实机两个偏置不同，需要确认该用哪个。当前保留原版行为。
4. **铰链配对**：`p0`/`s0` 默认都是 `0,0,120,120,240,240`。若实际是交叉布置，分别改 `base_angles` / `platform_angles`。
5. **虚拟回零**：`home_*` 需先手动把平台放到该位置再 `G28`。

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
