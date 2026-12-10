# Klipper 三维写死点清单（N 维改造用）

**状态**：P0 清点完成，行号基于 commit `45adc072a` 的 `develop` 分支。

用途：把轨迹规划从三维改成 N 维时，逐一核对这些位置。分为
**必须改（规划核心）**、**保留 3 维 wrapper（外围，暂不改）**、**按运动学逐个迁** 三类。

---

## A. 必须改（规划核心，三处）

### A1. 位移长度 `move_d`（Python）

- `klippy/toolhead.py:25`
  ```python
  self.move_d = move_d = math.sqrt(sum([d*d for d in axes_d[:3]]))
  ```
  → 改为 N 维范数 `sqrt(sum(d*d for d in axes_d[:NDIM]))`。
- `klippy/toolhead.py:26-31`：extrude-only 判定依赖"前 3 维为 0"，N 维后要改成
  "规划轴全为 0，只剩挤出轴"，否则旋转轴单独运动会误判成挤出。
- `klippy/toolhead.py:41` `self.min_move_t = move_d / velocity`、`:47` `delta_v2`、`:51` `mcr_delta_v2`
  都基于 `move_d`，随 A1 自动跟随。

### A2. 拐角 junction 点积（Python）

- `klippy/toolhead.py:79-81`
  ```python
  junction_cos_theta = -(axes_r[0] * prev_axes_r[0]
                         + axes_r[1] * prev_axes_r[1]
                         + axes_r[2] * prev_axes_r[2])
  ```
  → 改为 N 维点积 `-sum(axes_r[i]*prev_axes_r[i] for i in range(NDIM))`。
  注意：`axes_r` 是归一化方向向量，N 维归一化由 A1 的 `move_d` 决定，两者必须同时改。

### A3. 梯形曲线插值（C，trapq）

- `klippy/chelper/trapq.h:6-11` `struct coord`：`double x,y,z` / `double axis[3]` → `double axis[NDIM]`。
- `klippy/chelper/trapq.h:15-18` `struct move` 的 `start_pos, axes_r`（coord 类型）随之扩展。
- `klippy/chelper/trapq.h:27-32` `struct pull_move`：`start_x/y/z`、`x_r/y_r/z_r` → 数组。
- `klippy/chelper/trapq.h:41-46` `trapq_append()` 签名：3 对 start/axes → 数组指针 + NDIM。
- `klippy/chelper/trapq.h:48-49` `trapq_set_position()` 签名：`pos_x/y/z` → 数组。
- `klippy/chelper/trapq.c:31-38` `move_get_coord()`：三维分量插值 → NDIM 循环。
- `klippy/chelper/trapq.c:121-128` `trapq_append()` 组装 start_pos/axes_r → NDIM。
- `klippy/chelper/trapq.c:225-227` `trapq_set_position()` → NDIM。
- `klippy/chelper/trapq.c:239-244` `copy_pull_move()` → NDIM。
- `klippy/chelper/__init__.py:96-113` CFFI cdef：`pull_move` 字段、`trapq_append`、
  `trapq_set_position` 签名同步。新增 `trapq_append_nd()` 入口。

### A4. Python → C 调用点（主 toolhead，必须传 N 维）

- `klippy/toolhead.py:284-289`（`_flush_lookahead` 主队列）
- `klippy/toolhead.py:468-473`（`flush` / `runout`）
  两处都传 `move.start_pos[0:2]` 和 `move.axes_r[0:2]`，改 N 维后改走 `trapq_append_nd()`。

---

## B. 保留 3 维 wrapper（外围，暂不改，靠 wrapper 兼容）

这些调用方走独立的 trapq，只共享时间基准，不进主规划空间。保留旧 3 维签名即可，
不需要立即迁到 N 维：

- `klippy/kinematics/extruder.py:175,250`
- `klippy/extras/force_move.py:37,83`
- `klippy/extras/manual_stepper.py:32,68,174`（`GCODE_AXIS` 机制）
- `klippy/extras/motion_queuing.py:71` `lookup_trapq_append()` —— 这里决定导出哪个入口；
  要同时导出 `lookup_trapq_append_nd()`，旧的继续指向 wrapper。

---

## C. 坐标/轴定义（P2 改）

- `klippy/gcode.py:12-21` `class Coord(tuple)`：固定 `x/y/z/e` 四个 property，
  `__new__` 补齐到 4 维。→ 改为按 `axis_map` 命名的 N 元组（保留 x/y/z/e 兼容 property）。
- 新增 `klippy/extras/axis_config.py`：解析 `AXISn_NAME/ROTATES/SCALE/LIMIT`，
  构建全局 axis_map，供 gcode/toolhead/kinematics 共用。

---

## D. 运动学回调（按运动学逐个迁，P3/P5）

itersolve 的核心接口 `calc_position_cb(sk, move, move_time) -> 单电机标量` **不变**，
但回调内部要从 `move` 读取 N 维 coord：

- `klippy/chelper/itersolve.c`：`itersolve_calc_position_from_coord()` 读 coord 分量、
  `itersolve_set_position(x,y,z)` 签名 → NDIM。
- `klippy/chelper/kin_cartesian.c` / `kin_corexy.c` / `kin_delta.c` 等：读 `coord.x/y/z` → `axis[i]`。
- `klippy/chelper/kin_rss6.c`：当前姿态靠 `rss6_stepper_set_pose()` 全局设置（RSS6_POSE），
  P5 阶段改为从 N 维 coord 的 A/B/C 分量直接读姿态，实现姿态随路径连续插补。

---

## E. 校验方式

- **A1/A2**：纯 Python 单测（见 `tools/nd_vector_math.py` + `tools/test_nd_vector_math.py`），
  N 维算例与手工计算比对，且 NDIM=3 时与旧公式逐位一致。
- **A3**：本机无 gcc，用 pycparser 语法校验 + CFFI cdef 校验 + 树莓派首次编译日志。
- **回归**：NDIM=3 的全部现有配置（cartesian/corexy/delta/rss6）行为不变。
