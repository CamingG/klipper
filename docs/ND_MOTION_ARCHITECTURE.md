# Klipper 多逻辑轴运动框架设计（RFC）

**状态**：设计稿。2026-12-10 重大方向修正：从"改 C 内核做高维 TCP"改为
"用现有 extra_axes + Python 层 N 维 move_d/junction 做多逻辑轴联动"。

## 核心目标（以用户 2026-12-10 澄清为准）

用户要的**不是五轴 TCP 联动**，而是 **Marlin 式多逻辑轴系统**：

1. **逻辑轴多**：默认 9 个（XYZABCUVW），可配置增减；每轴能单独精确控制、
   单独设零（G92）、单独查询（M114 风格）、有自己的单位/限位/速度/加速度。
2. **一次联动最多三轴**，但**任意三个轴都能组合**（XYA、UVW、XZB…）。
3. **准确控制**：联动时合成速度按 N 维向量范数标定，不能超标。

明确**不做**：高维 TCP 连续姿态插补（五轴/六维）。6-RSS 维持现有 `rss6`
运动学单独跑（全局 `RSS6_POSE` 姿态），不纳入这套多轴联动系统。这是"最小改动"约束。

---

## 0. 关键结论：C 内核不用改

原方案要把 C 层 `struct coord`/`trapq_append` 改成 N 维 —— **过度设计，已放弃**。
Klipper 现有的 `extra_axes` 机制（manual_stepper 的 `GCODE_AXIS`）已经具备 N 维联动的
全部执行能力：

| 能力 | 现有机制 |
|---|---|
| 每轴独立 trapq | 注册 GCODE_AXIS 后每轴有自己的 trapq |
| 时间同步 | 各轴 `process_move` 共用主 move 的 `accel_t/cruise_t/decel_t` |
| 分量缩放 | 各轴速度/加速度 = 主值 × `axis_r[i]` |
| 任意轴组合 | G1 写哪几个轴，`axes_d` 对应分量就非零 |

**唯一缺的**：`Move.move_d` 用三维算（`toolhead.py:25`），`junction` 点积只用 xyz
（`:79-81`）。改这两处为 N 维即可。

**验证**：`tools/extra_axes_nd_equivalence.py`（12 项全过）证明：
- `G1 X10 A5` 段末位置精确（X=10, A=5）；合成速度从超标 55.9 → 准确 50.0；
- 纯 XYZ 移动改前改后**逐位一致**（向后兼容）；
- 四轴 `G1 X10 A5 B3 U7` 各轴精确、合成速度准确。

**必须改（仅 Python 层，2 处）**：

```
move_d   = ||axes_d||  排除 E 轴，对 9 个逻辑轴求 N 维范数
junction = 向量点积    对 9 个逻辑轴求点积，不用只算 xyz
```

**不用改**：C 层 trapq/coord、itersolve、所有运动学、force_move、extruder、manual_stepper 的
trapq 调用。双 X/Z2 冗余仍属运动学映射层。

**要新增**：可配置轴定义模块（`axis_config.py`），解析轴名/单位/限位/旋转标志/折算系数。

## 1. 设计目标

1. **多逻辑轴**：默认 9 个（XYZABCUVW），配置可增减；每轴独立单位/限位/速度/加速度。
2. **准确控制**：每轴支持单独设零（G92）、单独查询、单独点动；联动时合成速度按 N 维范数标定。
3. **任意三轴联动**：一次 G1 最多写三个轴参数，任意组合；G1 不写的轴保持模态。
4. **零 C 层改动**：全部规划改动在 Python 层，执行层复用现有 extra_axes 多 trapq + 时间同步。
5. **兼容现有配置**：已有 Cartesian / CoreXY / Delta / rss6 配置不改或最小改动即可运行；
   纯 XYZ 移动改前改后逐位一致（已验证）。
6. **保留 Klipper 架构**：主机/MCU 分离、Python extras、网络控制、`rjmodule` 全部保留。

## 2. 坐标模型

- **不引入编译期 NDIM，不改 `struct coord`**。沿用 Klipper 的 `commanded_pos` 动态列表：
  `[x, y, z, e, A, B, C, U, V, W]`
  - 索引 0,1,2 = XYZ（主轴）
  - 索引 3 = E（挤出机，**不进联动范数**）
  - 索引 4..9 = 6 个可配置逻辑轴
- **逻辑轴 vs 物理电机**：
  - 逻辑轴 = G-code 里的轴名，每个有名字、单位（mm 或度）、限位、折算系数。
  - 物理电机 = 实际 stepper，由 GCODE_AXIS 注册绑定到某个逻辑轴（一轴一电机）。
  - 冗余（双 X、双 Z）是多个电机映射到同一逻辑轴，由运动学内部同步，不占规划维度。
- **旋转轴量纲**：旋转轴（如 A/B/C 配 `ROTATES=true`）用度，进入 `move_d` 前按折算系数
  换算到等效 mm（"虚拟半径"），使联合速度量纲可比。折算系数可配置。
- **最多三轴联动是应用约定**：规划器不设硬上限，由 G1 参数里非零分量个数决定；
  当前约定一次最多写三个轴，未来放宽无需改架构。

## 3. 改动点（全部 Python 层）

| 文件 | 改动 |
| --- | --- |
| `klippy/toolhead.py:25` | `move_d` 从 `axes_d[:3]` 改为对 9 个逻辑轴求范数（排除 E 索引 3） |
| `klippy/toolhead.py:79-81` | junction 点积从 `axes_r[0..2]` 改为对 9 个逻辑轴求和 |
| `klippy/toolhead.py` | `Move.is_kinematic_move` / extrude-only 判定适配：旋转轴单独运动不能误判为挤出 |
| 新 `klippy/extras/axis_config.py` | 解析轴定义（名字/单位/限位/旋转/折算），注册 GCODE_AXIS，构建 axis_map |
| `klippy/gcode.py` | `Coord` 增加按名字访问新轴的 property（保留 x/y/z/e 兼容） |

**不改**：C 层 trapq/coord/itersolve、所有运动学实现、force_move、extruder、
manual_stepper 的 trapq 调用。这些维持现状即可获得新规划行为。

**现成可复用**：`manual_stepper` 的 `GCODE_AXIS` 机制已提供每轴独立 trapq、
限位（`pos_min/pos_max`）、速度/加速度限制、`SET_POSITION`/`G92` 语义、时间同步。
`axis_config.py` 主要做"配置驱动批量注册 + N 维范数接入"，不需重写执行层。

## 4. 六轴 6-RSS 的处置（最小改动）

- 6-RSS 维持现有 `rss6` 运动学单独跑（frame 位姿由 `RSS6_POSE` 全局设置）。
- 不纳入多轴联动系统；姿态连续插补暂不做。
- 若将来需要，再评估是否给 6-RSS 单独开一条 6 维规划通路（不在本期范围）。

## 5. 分阶段路线

| 阶段 | 内容 | 可验证产出 |
| --- | --- | --- |
| P0 | 本文 + 写死点清单（`ND_3D_HARDCODE_INVENTORY.md`）+ 数学参考实现与单测 | 已完成：26 项 + 12 项单测全过 |
| P1 | 改 `toolhead.py` 的 `move_d`（N 维范数排除 E）与 junction（N 维点积），处理 extrude-only 判定 | 本机纯 Python 单测：多轴联动位置精确、合成速度准确、纯 XYZ 逐位回归通过 |
| P2 | 新增 `axis_config.py`：配置驱动注册 9 个逻辑轴（复用 GCODE_AXIS），解析单位/限位/旋转/折算 | 配置文件驱动，G1 可写 ABCUVW；各轴限位/设零/查询生效 |
| P3 | 实机低速验证：单轴点动、两轴/三轴联动、拐角减速、合成速度核对 | 实机轨迹正确、无超速、无丢步 |

**P1–P3 全部是 Python 层，无 C 编译依赖，可在树莓派直接拉取运行。**

## 6. 风险与对策

- **`extra_axes` 的 junction 保守性**：额外轴各自 `calc_junction` 取 min（见 manual_stepper.py:193-197），
  与新 N 维点积叠加可能过度降速。对策：P1 单测核对拐角速度，必要时调整额外轴 junction 实现。
- **extrude-only 误判**：`move_d < 1e-9` 判定为挤出专用 move；若只有旋转轴动且折算后位移很小，
  需确保不被误判。对策：P1 补旋转轴单独运动用例。
- **旋转轴折算系数**：选错会导致联动速度失真。对策：默认按工具半径折算，可配置，仿真核对。
- **与上游分叉**：改动集中在少数 Python 文件 + 新增 extras，减少就地修改行数便于合并。

## 7. 当前进度

P0 完成（RFC 方向修正 + 写死点清单 + 2 套单测共 38 项全过）。等待评审后进入 P1（Python 层 move_d/junction 改动）。

### 相关文件
- `docs/ND_MOTION_ARCHITECTURE.md`（本文）
- `docs/ND_3D_HARDCODE_INVENTORY.md`（三维写死点清单，含被放弃的 C 层清单，供参考）
- `tools/nd_vector_math.py` + `tools/test_nd_vector_math.py`（N 维数学参考 + 26 项单测）
- `tools/extra_axes_nd_equivalence.py`（12 项：证明 extra_axes + N 维 move_d 等价联动，无需改 C）
