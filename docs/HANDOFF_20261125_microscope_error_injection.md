# 交接说明：显微成像单元、执行链误差注入与接触验证（2026-11-25）

给 GPT-6 Astra。仓库：kj-ubuntu `~/Projects/MicroManiURDF`，分支 `feat/microscope-error-injection`（基于 `main` 的 `2c351dd`，共 3 个提交，未推送）。

| 提交 | 内容 |
|---|---|
| `e6c0403` | 显微相机、误差注入、数据契约 v4、相机尺寸去硬编码、若干缺陷修复 |
| `5a75462` | 显微镜对准空中对插点，工作距离 100 mm，新增选位检查脚本 |
| `b22ea98` | 三档间隙接触验证脚本，机身改为 Ø50×250 mm，选位检查改为两件共轴摆放 |

**用户对当前显微图像不满意，显微成像单元需要你重新配置。** 要求见第 4 节，配置方法见第 5 节。

---

## 1. 修改与新增

### 1.1 数据契约 v4（`isaacsim_tools/micromani_sim_contract.py`）

- 新会话默认 `micromani.sim.operator_sides.v4`；v3、v1 仍可续录、导出、回放。
- 新增两路图像：`observation.images.micro`、`observation.images.micro_roi`。
- 每路相机有自己的尺寸（`camera_keys`、`camera_shapes`），不再写死 640×480。
- v4 的 `observation.state` 含义与实机对齐：
  - 12 个轴：记录注入误差之前的指令参考值，对应实机运动控制卡 `dmc_get_position` 的指令计数。
  - 夹爪：记录实测开口，并按实机读数精度量化（26 mm / 255 档 ≈ 0.102 mm）。
- 注入误差后的实际关节位置写入来源记录 `measured_state`（导出在 `provenance/`），不进入网络输入。
- 保留 `observation.grip_force`（2 维，N，操作者侧顺序），与真机后续要加的字段同名。

### 1.2 显微成像单元（`isaacsim_tools/micromani_microscope.py`，配置 `config/microscope_camera.json`）

- 两路同一光心的针孔相机：
  - `micro`：4K 传感器整幅视野的缩小图；
  - `micro_roi`：从 4K 传感器上按原分辨率裁出的一块，中心由 `roi_center_px` 指定。
- 相机只在运行时 stage 中创建（`apply_to_stage`），不改写 USD 文件，舞台哈希不变。
- 几何由配置算出：
  - 眼点 = 对准点 + 工作距离 ×（方位角、仰角方向）；
  - 焦距 = 工作距离 × 传感器宽 / 视野宽。
- 景深默认关闭。

### 1.3 执行链误差注入（`isaacsim_tools/micromani_error_injection.py`，配置 `config/sim_error_injection.json`）

链路：指令 →（延迟）→ 运动规划参考 →（直线轴偏差、空程，转轴重复定位）→ 物理驱动。

| 误差项 | 实现 | 默认占位值 |
|---|---|---|
| 直线轴负载偏差 | 每段每轴一个常值偏差，符号随机 | 0–20 μm |
| 直线轴空程 | 间隙算子：指令越过 ±半间隙后输出才跟随 | 0–5 μm |
| 转轴重复定位 | 该轴每收到新目标，重新抽一次 | ±10 mdeg（±0.01°） |
| 延迟 | 指令晚若干帧进入运动规划；观测延迟并入此项 | 2 帧（67 ms） |
| 夹持位姿偏差 | **未实现**（`implemented=false`），计划在复位时随机化零件在凹槽内的位置 | — |

- 每段按 `--error-seed + 段号` 抽样，实际参数写入 `session.json` 的 `episodes[].errorInjection`。
- 运动规划用“实测减去注入量”判断到位和急停保持。否则规划器会把注入的偏差当成跟踪误差，一直卡在 settling 并拒绝新指令。
- 关闭注入：把配置里的 `enabled` 改成 `false`。

### 1.4 录制器（`isaacsim_tools/micromani_record_session.py`）

- 新参数：`--microscope-config`、`--error-config`、`--error-seed`。
- 显微相机按契约加入相机集合；相机同步、尺寸检查按每路相机各自的尺寸进行。

### 1.5 缺陷修复

1. 录制、导出、契约、预览中写死 640×480，加入其他尺寸的相机会报错 → 改为按每路相机的尺寸检查。
2. `micromani_replay_lerobot.py` 的版本白名单漏掉 v3，v3 数据集无法回放 → 已补上。
3. 续录时不核对标定文件与原数据集是否一致 → 现在不一致会报错。
4. `tests/manual/check_assembly_clearance.py` 使用了 `sys` 但没有 import → 已补上。

### 1.6 新增脚本与测试

| 文件 | 作用 |
|---|---|
| `tests/test_microscope_injection.py` | 显微几何、v4 契约、误差注入、5 路相机 LeRobot 导出往返，共 10 项 |
| `isaacsim_tools/micromani_microscope_check.py` | 显微选位检查：双臂摆到空中对插姿态，零件运动学摆放，渲染候选方位，并计算机身与双臂的最小间距 |
| `tests/manual/check_insertion_levels.py` | 三档间隙接触验证（金腔 L1/L2/L3 插入套筒孔），可选物理频率、偏心、是否锁定姿态、求解迭代数 |

文档：`docs/SIM_RECORDING_WORKFLOW.md` 新增 v4 一节；`docs/ASSEMBLY_PHYSICS.md` 新增三档间隙接触验证一节。

---

## 2. 验证结果

- `scripts/run_sim_checks.sh`：76 项通过（1 项因缺 OpenUSD 绑定跳过）。
- Isaac 烟测：录 10 帧（5 路相机），导出 LeRobot 并重新加载，通过。
  - 直线轴实测与指令相差 6–19 μm，与抽到的偏差参数一致。
- 接触验证（零件与夹指均为 SDF，contactOffset 2 μm，TGS 32/8）：
  - **姿态锁定**：3 档 × 960/1920/3840 Hz × 偏心 0、0.5、2 倍间隙，共 27 组全部插入，最大穿透 < 0.3 μm。960 Hz 足够，录制器默认不变。
  - **姿态自由，L1 偏心 2 倍间隙**：未通过。金腔在孔口翻转 6°–11° 后被压进孔内，穿透 16–40 μm。减小步长、迭代加到 128 都没有用。
    - 疑似原因：测试每步强制把轴向速度设为 2 mm/s，相当于推力无上限。
    - 待办：改用“运动学驱动体 + 限力柔顺关节”重测。
- 与真机对比：
  - 数据集都是 30 fps；底层运动环真机 1000 Hz，仿真 960 Hz（要能被 30 整除）。
  - 真机力信号有 10 Hz 低通，仿真没有。仿真腕部力目前在训练中屏蔽，以后启用时要补上同样的滤波。

---

## 3. 显微成像单元：当前配置为什么不对

当前 `config/microscope_camera.json`：

| 参数 | 当前值 | 含义 |
|---|---|---|
| `target_world_m` | [-0.0071, -0.1000, 0.3203] | 同步装配示例（`outputs/table_sensor_only/sync05`）保持插装时两侧 TCP 的中点 |
| `working_distance_m` | 0.100 | 用户给定，保持不变 |
| `elevation_deg` / `azimuth_deg` | 45 / 90 | 45° 斜视；+Y 后方一侧 |
| `fov_width_m` | 0.005 | 视野 5.0×2.8 mm，每像素约 1.3 μm |
| `micro_resolution` | [1280, 720] | 整幅缩小图 |
| `roi_size_px` | [768, 768] | 局部图约 1.0×1.0 mm |

问题（用户原话要点）：

1. **视野太小。** 为了精度牺牲了视野，只能看到套筒和金腔的一小部分；看不到两件的全貌，更看不到“接近接触”的过程。
2. **视角不是用户要的。** 用户要的是“俯视装配插装区域”，参考画面里能看到整件零件（带缺口的法兰、端面、内孔）和背景表面。见参考截图（用户上传，三锵泰达的显微视频截图）：零件端面和法兰完整在画面内，斜着往下看，四周还留有余量。

---

## 4. 用户想要的效果

- **视野优先，精度让步。** 每像素约 4 μm 可以接受，“看不清就看不清”。
  - 4K 传感器 3840 像素 × 4 μm ≈ 15.4 mm，视野约 15.4×8.6 mm。
- **一张整幅图里要同时看到**套筒（法兰外径约 9 mm）和金腔（外径 2.7 mm，长 2.5 mm）的全貌，包括两件从靠近到接触、再到插入的全过程，零件四周要留余量。
- **视角**：从上往下斜着看装配插装区域，效果接近参考截图。工作距离 100 mm 不变。
- **不能和双臂干涉**：机身按 Ø50×250 mm 估算；也不要挡住全局相机的视线。

---

## 5. 配置方法

### 5.1 只改配置文件

编辑 `config/microscope_camera.json`，代码不用改。

| 字段 | 作用 | 建议起点 |
|---|---|---|
| `fov_width_m` | 整幅视野宽度；每像素尺寸 = 视野宽 / 3840 | **0.016**（≈4.2 μm/px，视野 16.0×9.0 mm） |
| `working_distance_m` | 物镜到对准点的距离 | 0.100（用户给定，不改） |
| `target_world_m` | 视野中心对准的世界坐标（m） | 先用当前值；如看插装全过程，可沿 X 往套筒一侧移 1–2 mm，让两件都在画面内 |
| `elevation_deg` | 视线与水平面夹角；越大越接近正上方俯视 | 45°、60° 两个都渲染出来给用户选 |
| `azimuth_deg` | 显微镜所在的水平方位；90 = +Y 后方，-90 = -Y 前方 | 90。前方会挡全局相机，见 5.3 |
| `micro_resolution` | 整幅缩小图分辨率，必须保持 16:9 | [1280, 720]（≈12.5 μm/px）或 [1920, 1080]（≈8.3 μm/px），和用户确认 |
| `roi_size_px` / `roi_center_px` | 4K 原分辨率局部图的大小和中心（4K 像素坐标） | 视野放大后，768 px ≈ 3.2 mm；中心放在插装接触处 |
| `depth_of_field` | 景深；`enabled=true` 时按 `f_stop` 渲染离焦 | 先关闭；视角定下来后再开 |

焦距由代码自动算：焦距 = 工作距离 × 6.144 mm / 视野宽。例如视野 16 mm 时，焦距 ≈ 38.4 mm。

### 5.2 渲染检查

```bash
cd ~/Projects/MicroManiURDF
$HOME/isaacsim-5.1.0/python.sh isaacsim_tools/micromani_microscope_check.py \
  --out outputs/microscope_check_<日期> --azimuths=90 --insert-depth-m=-0.0005
```

- 每个方位输出 `az<方位>_microscope.png`、`az<方位>_microscope_roi.png` 和 `report.json`，耗时约 2 分钟（加载场景较慢）。
- `--insert-depth-m`：金腔封底端进入套筒孔的深度。正值表示已插入，负值表示还差这么多没接触。可以用 -0.001、-0.0003、0、0.0014 各渲一张，给用户看接近到插入的过程。
- 当前视角相关参数（仰角、视野、工作距离）只从配置文件读取。要比较 45° 和 60°，改配置后各跑一次；也可以给脚本加一个 `--elevations` 参数。
- `report.json` 里的三个间距都要为正：
  - `body_clearance_min_m`：机身与双臂所有连杆的最小间距（沿整条同步装配轨迹）；
  - `sightline_clearance_at_insertion_m`：视线离非指尖连杆的距离，太小会被遮挡；
  - `global_camera_sightline_clearance_m`：机身离全局相机视线的距离。
- 机身尺寸参数：`--body-radius-m 0.025 --body-length-m 0.25`（已是默认值）。

### 5.3 已知选位结论（视野 5 mm、仰角 45° 时测得，视野和仰角改了要重测）

| 方位 | 机身-双臂最小间距 | 视线余量 | 离全局相机视线 |
|---|---|---|---|
| +Y 后方（90°） | 15.5 mm | 26.5 mm | 75 mm |
| -Y 前方（-90°） | 26.3 mm | 26.5 mm | 8.8 mm（会挡全局相机） |

- 仰角改大后，机身更靠近双臂上方的连杆，务必重跑干涉检查。
- 干涉只按同步装配示例那一条轨迹算过；从物料台边缘凹槽取件时姿态不同，有那些轨迹后要复查。

### 5.4 改完后必须同步的地方

1. `tests/test_microscope_injection.py` 的 `test_default_geometry` 按当前配置写了焦距（`100 * 6.144 / 5`）、像素尺寸、工作距离和方位符号。改配置后要同步修改，再跑 `bash scripts/run_sim_checks.sh`。
2. 如果改了 `micro_resolution` 或 `roi_size_px`，数据集里这两路图像的形状会变。已录的 v4 会话不能续录（契约元数据不一致），要新建数据集。
3. `docs/SIM_RECORDING_WORKFLOW.md` v4 一节里的分辨率和视野数字要一起改。

### 5.5 选位检查的局限

`micromani_microscope_check.py` 是把零件直接摆到位（运动学固定），不是真实夹取，指尖与零件的相对位置只是近似。

- 零件摆放规则（物料台上的初始姿态绕世界 Y 轴转 -90°，使轴线沿 X）：
  - 套筒：原点在轴线中点，孔口在物料台姿态的 +Z 端；
  - 金腔（`gold_cavity_1`）：原点在开口端，封底端在其下方 2.492 mm。
- 要看真实的接近过程，需要脚本专家或 `examples/synchronized_assembly` 的控制器跑一次完整插装，并在其中加入显微相机。完整插装约 24 分钟。

---

## 6. 未完成事项

1. 按第 4 节重新配置显微成像单元，渲染给用户确认。
2. 夹持位姿偏差注入（复位时随机化零件在凹槽内的位置）。
3. 姿态自由时的接触穿透：用限力柔顺驱动重测；未解决前，零件明显倾斜（大于约 1°）的插装片段不作为可信接触数据。
4. 仿真力信号补 10 Hz 低通（与真机一致），在启用仿真腕部力之前完成。
5. 上位机（E2EAPP_MicroMani）录制器尚无 `observation.images.micro`、`observation.images.micro_roi`、`observation.grip_force` 字段，真机加显微相机和夹持力时要同名同单位加入，并升级它的契约版本。
6. 所有误差和显微参数均为占位值，待实机数据回来后标定。
