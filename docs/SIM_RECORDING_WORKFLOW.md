# 本地仿真采集与 AppStation 数据规范适配

本流程参考 E2EAPP_MicroMani `3efb583` 的 episode 生命周期、数值契约、同帧对齐与可追溯要求。Isaac Sim 内部使用模型侧 SI 坐标；训练数据使用操作者侧 μm、mdeg、夹口间距 mm。数据来源始终标记 `isaac_sim`。

## 数据契约

新会话使用 `micromani.sim.operator_sides.v3`，参照实机的 `appstation.dual_arm.operator_sides.v2`。v3 将模型旋转字段按 RX、RZ、RY 标注，保持原有数值顺序。v1 继续支持续录、导出和回放。两者具有相似字段和单位，但仿真无真实编码器脉冲、硬件去皮校准与实测电子噪声。`hardwareCompatible=false` 防止仅凭 14 维 shape 宣称兼容；实机软件需要显式增加仿真导入适配才能接受本数据。

2026-11-07 用户确认：模型左右与硬件左右一致，操作者左对应模型右；双侧夹爪零位间距均为 0 mm。已写入 `config/simulation_data_contract.json`。模板保留空值，未确认侧序或零位时拒绝创建契约。

| 内容 | 仿真输入 | 导出数据 |
|---|---|---|
| 平移 | 关节 m | 相对于配置零位的 μm |
| 旋转 | 关节 rad | 关节角 mdeg（不是末端欧拉角） |
| 夹爪 | 两个手指位移的平均值 m | 零位间距 + 开合方向 × 平均位移 × 2000，mm |
| 侧序 | 模型左、模型右 | 操作者左（模型右）、操作者右（模型左） |
| 力 | 两腕关节反力，N / N·m | `observation.force_left/right`，各 6D，按操作者侧序 |
| 相机 | 模型安装角色 | `observation.images.global/wrist_left/wrist_right`；不随数值侧序交换 |
| 状态／动作 | 各 14D | `observation.state` / `action`，各 14D |

夹口间距由两个反向手指关节得到，当前最大 20 mm。原始帧及导出溯源保留四指接触力和每爪双指接触标志，顺序为模型左后模型右。不要复制实机工作站的 26 mm 起始夹口要求。`motion_sign` 默认沿 URDF 正方向；`motion_zero_si` 默认 URDF 零位。迁移到其他零位、模型或实机时，先重新标定，再创建新数据集。

力来源为 Isaac 关节反力，使用 joint metadata 的索引加 1，不能使用 DOF 索引。读数按现有 HKVL-36A 范围量化；不提供真实传感器校准或电子噪声保证。力保持模型 joint6 child frame，未声称与实机传感器坐标标定一致。

## 本地启动

先导入 URDF 并配置三路相机，生成 USD。新录制器要求现有场景已经配置完成；不连接历史云端服务。

```bash
cd /path/to/MicroManiURDF
export ISAACSIM_PYTHON=/home/nkj/isaacsim-5.1.0/python.sh
export MICROMANI_STAGE=/absolute/path/micromanipulator_scene.usd
export MICROMANI_SESSION_NAME=demo_001
export MICROMANI_TASK='Pick and place micro component'
bash isaacsim_tools/run_micromani_local.sh record
```

录制器独占默认 UDP `127.0.0.1:49010`。不要同时启动旧控制桥占用该端口。PICO gateway 可以继续向该地址发送 `{"axes": [14 个模型侧 SI 绝对目标]}`。跨机器接收时显式传入 `--host`；不要把实机单位的数据直接发送到这个 UDP 接口。

终端命令：

- `start`：开始一个新 episode。
- `save success` / `save failure` / `save unlabeled`：停止该段写入并保存结果标签。
- `discard`：将当前段标记为丢弃；保留原始文件用于追溯，导出时排除。
- `reset`：在未录制时将模型设置为 home 目标。不会自动假定工件已复位。
- `finish`：结束会话；未保存／丢弃的段必须先处理。

首段及 reset 后由操作者检查相机、夹口和场景状态再 `start`。没有新 UDP 指令时保持最近的绝对目标，并显式记录 `action_held` 和原指令时间；这是位置保持，不是假造新的人类动作。`initial_home_hold`、`manual_reset` 和 `synthetic_smoke` 与 UDP 操作来源分别记录。

关闭窗口、Ctrl+C、终端 EOF 或采集异常将当前段标记为 interrupted。使用相同参数及 `MICROMANI_RAW_SESSION=/absolute/path/session` 加 `--resume` 重新打开后，先 `discard` 中断段再继续。续录要求任务、FPS、主 USD 路径及哈希、完整数据契约一致；索引不重用。主 USD 哈希不覆盖外部引用资产，外部资产变化应另建数据集。

## 仿真时钟与质量门控

新流程使用每步 `1/fps` 的物理与渲染步长。先读同一仿真步的状态、力和三相机，再记录即将施加的绝对目标，最后执行动作并推进一步。

采集前仅刷新渲染、不推进物理，最多等待 12 次刷新，让三路相机原始 rendering_time 与当前物理时间一致。超时即失败；不再使用常量偏移调整旧帧时间。后续要求同速、同一步，相机时间必须推进。缺图、无效数值、不同步、时钟跳步／倒退和越界动作不能静默补零、补旧帧。相机异常会中断 episode。不能将名义 30 FPS 理解为墙钟性能保证；同步写盘可能降低运行速度，但不改变仿真时间间隔。

写入在单个仿真循环中串行执行，保存发生在前一帧完整写入之后；无需复制实机异步采样线程。中断段不允许导出。每段保存结果标签和契约快照；原始帧保存仿真时间、各源时间和动作来源。

## 导出与验证

使用已安装 LeRobot 的 Python：

```bash
export LEROBOT_PYTHON=/path/to/lerobot/python
"$LEROBOT_PYTHON" isaacsim_tools/micromani_convert_to_lerobot.py \
  --raw-session datasets/raw/demo_001 \
  --output-root datasets/lerobot/demo_001 \
  --image-dtype image
```

也支持 `--image-dtype video`，需要该 LeRobot 环境的编码依赖。导出包含全部 saved episodes，排除 discarded；原始 episode 索引与 LeRobot 连续索引的映射保存在 `meta/micromani_info.json`。逐帧来源记录在 `provenance/`。契约同时写入 `meta/info.json` 和旁路元数据；部分 LeRobot 版本忽略未知扩展字段，消费者必须显式读取契约。

导出前验证连续帧、时间、有限值、动作范围、图像尺寸及 RGB 模式。导出到临时目录后重新加载 LeRobot，验证动作与三相机 shape，再发布结果。`--overwrite` 成功时保留旧输出为 `.backup-*`；验证失败不会替换原输出。

## 回放

新契约在回放前转换回模型侧 m/rad/单指 m，并验证全部动作。旧无契约 SI 数据必须显式加 `--allow-legacy-model-si`；未知契约始终拒绝。

```bash
"$LEROBOT_PYTHON" isaacsim_tools/micromani_replay_lerobot.py \
  --dataset-root datasets/lerobot/demo_001 --host 127.0.0.1 \
  --transport udp --port 49010
```

UDP 用于新录制器，不提供 ACK；TCP 用于旧控制桥，ACK 只表示进入队列，不证明物理执行完成。正式数据不得把回放误标为真人示教。

## 验证入口

```bash
LEROBOT_PYTHON=/path/to/lerobot/python bash scripts/run_sim_checks.sh
bash scripts/run_local_checks.sh
# 真实 Isaac 仿真短测试，固定 home 目标，非示教数据：
LEROBOT_PYTHON=/path/to/lerobot/python bash isaacsim_tools/run_micromani_local.sh smoke
```

旧 `micromani_collect_isaac.py` 和云端流水线保留作为 legacy 原格式测试。Isaac 插件现有 `Run E2E Smoke` 按钮仍调用旧云端流程；本地新流程使用上述终端入口，不从该按钮启动。

## 2026-11-09 本机修复

测试脚本默认使用项目 `.venv-lerobot/bin/python`；可用 `LEROBOT_PYTHON` 覆盖。
依赖在独立环境中安装：`uv pip install --python .venv-lerobot/bin/python --torch-backend cpu -r requirements-sim.txt`。
CPU PyTorch 用于数据导出；Isaac Sim 保持其自带 GPU Python 环境。

`scripts/open_simulation.sh` 打开可见窗口，完成 60 帧合成 home 保持录制后继续展示场景。关闭窗口结束。
真实录制使用原 `record` 入口；合成验证不是人类示教。

重复配置会复用灯光/标记变换，并显式设置夹指凸包碰撞近似。该近似不是精密接触几何标定。

## 初始姿态防干涉（2026-11-09）

模型侧初始目标：左 [0.002, 0.005, 0.034, 0, 0, 0, 0.004]；右 [0.002, 0.045, 0.034, 0, 0, 0, 0.004]，单位 m/rad/单指 m。
两侧回撤并前后错开 40 mm；不改变关节限位、CAD 网格或左右侧定义。
CAD 回归检查要求左右臂所有链接的世界 AABB 距离至少 5 mm，左右夹指至少 10 mm；本次夹指下界约 17 mm。
场景构建同时检查运行时夹指包围盒，并保存 home 链接姿态和驱动目标，避免仅改录制时的状态。
此验证覆盖初始姿态，不保证任意外部动作全程无碰撞。
外观随后依据更新后的 PLATFORM_HARDWARE.md 和本地参考照片配置，见下节。

## 型号参考外观（2026-11-09）

最新默认场景：`outputs/hardware_alignment_tip_20261109/micromani_equipped.usda`。
依据 `PLATFORM_HARDWARE.md` 与其中的本地实物/目录图片配置：KXL滑台银色金属、电机黑色；KRW/KGW黑色机构；EPG深灰黑色夹爪；HKVL银色筒身和深色端面。
实现位于 `isaacsim_tools/micromani_appearance.py`。解除导入时父级强制白色材质，19个可见CAD网格分配部件材质，额外使用面子集区分6个电机和12组紧固件。纹理仅调节粗糙度，不修改CAD顶点或碰撞体。
相机整机型号未确认，未按IMX335参考模组替换其外壳；目录后缀、合并STL中的细节和微观粗糙度属于视觉近似。外观配置不修改关节行程或宣称完成实机参数标定。

## EPG颜色与材质细化

默认场景更新为 `outputs/epg_material_20261109/micromani_equipped.usda`，基于硬件对齐后的场景做材质覆盖，保留原相机、传感器、CAD、关节限位与初始姿态。
`micromani_epg_finish.py` 按已有CAD部件区分哑光炭灰机身、深黑端盖、半哑光夹指、银色滑块/接头、橡胶线缆和蓝色指示灯。参数来自产品照片的视觉近似；没有复制产品铭牌或声称测得真实表面反射参数。
查看近景：`scripts/open_simulation.sh --view-camera /World/EPG_Inspection`；该预览相机不加入三路训练图像。

## 其他机构参考图配色细化

当前默认场景为 `outputs/platform_photo_verified_20261109/micromani_equipped.usda`。
`micromani_platform_finish.py` 对现有CAD面细分黑色升降框架、银色电机端板/转接件/支架以及橡胶线缆。依据本地实机与型号照片近似配色，左右镜像分别映射；不修改机构几何与物理参数。EPG面集合与本次修改面集合保持不相交。重建材质子集时删除空集合，避免渲染器把空材质面集误应用到整个网格。

## v4：显微成像单元与执行链误差注入（2026-11-25）

新会话默认使用 `micromani.sim.operator_sides.v4`。v3、v1 会话仍可续录和导出，语义不变。

**显微成像单元**（配置 `config/microscope_camera.json`，数值为占位，待实机标定后只改此文件）

| 字段 | 分辨率 | 内容 |
|---|---|---|
| `observation.images.micro` | 1280×720 | 4K 传感器整幅视野缩小到 1/3，对准平面视野 18.0×10.125 mm，每像素 14.06 μm |
| `observation.images.micro_roi` | 768×768 | 4K 原分辨率局部图，对准平面覆盖 3.6×3.6 mm，每像素约 4.69 μm |

- 两路是同一光心的针孔相机；`micro_roi` 等价于从 4K 传感器上裁出一块，中心由 `roi_center_px` 指定。
- 当前取景使用 100 mm 工作距离、60° 仰角和后侧 105° 方位，光轴指向世界坐标 (−6.57, −100.02, 320.34) mm。该点独立于两指尖之间的摆件位置。18 mm 视野给直径 9 mm 的法兰留出上下余量。
- 用以下命令复核取景。每次从场景的初始状态独立摆件；给定的深度是取景用几何量。真实夹持、接触力和完整装配轨迹需另行验证。

  ```bash
  ~/isaacsim-5.1.0/python.sh isaacsim_tools/micromani_microscope_check.py \
    --out outputs/microscope_review_example --azimuths=90,105 --elevation 60 --insert-depth-m=-0.001
  ```

- 对照原图和几何报告位于 `outputs/microscope_verified_20261125/el{45,60}/`。每 15 帧沿 2673 帧示例轨迹检查一次末端网格和 Ø50×250 mm 机身包络，并检查终点。105° 方位下，45° 和 60° 仰角的机身到连杆采样最小间距分别为 7.82 和 4.29 mm；90° 方位分别为 15.70 和 11.57 mm。输出的间距属于几何抽样值。
- 相机只在运行时 stage 中创建，不改写 USD 文件，舞台哈希不变。景深默认关闭（`depth_of_field.enabled=false`）。

![两种仰角、两种方位的取景对照](media/microscope_comparison_20261125.jpg)

![60° 仰角、105° 方位；四个独立名义深度的整幅图和同光心局部图](media/microscope_approach_20261125.jpg)

**状态语义（与实机对齐）**

- `observation.state` 的 12 个轴记录注入误差之前的指令参考值，对应实机运动控制卡的指令计数；夹爪记录实测开口，并按实机读数精度（26 mm / 255 档）量化。
- 注入误差后的实际关节位置写入来源记录 `measured_state`，导出在 `provenance/`，不进入网络输入。

**误差注入**（配置 `config/sim_error_injection.json`，每段按 `--error-seed + 段号` 抽样，实际参数写入 `session.json` 的 `episodes[].errorInjection`）

| 误差项 | 实现 |
|---|---|
| 直线轴负载偏差 | 每段每轴一个常值偏差，幅值在 `linear_bias_um` 范围内，符号随机 |
| 直线轴空程 | 间隙算子：指令越过 ±半间隙后输出才跟随 |
| 转轴重复定位 | 该转轴每收到一个新目标，重新抽一次 ±`rotary_repeatability_mdeg` |
| 延迟 | 指令晚 `action_latency_frames` 帧进入运动规划（观测延迟并入此项） |
| 取料初始位姿偏差 | WLT 场景加 `--randomize-tray` 后，在启动时或显式执行 `reset tray` 时扰动槽内 33 件零件。XY 和绕世界 Z 轴的偏航均按槽型及尺寸约束。 |

- 运动规划用“实测减去注入量”判断到位和急停保持，否则注入的偏差会被当作跟踪误差，规划器一直处于 settling 并拒绝新指令。
- 关闭注入：把配置中的 `enabled` 改为 `false`。

启动盘面扰动后，`reset` 命令仍负责双臂回零。回到 home 且结束当前录制段后，可输入 `reset tray` 重新摆料。每次显式盘面复位将种子递增 1；连续输入 `start` 不会搬动零件。最近一次盘面复位的种子和逐件 (dx mm, dy mm, yaw °) 保存在各段 `errorInjection.last_tray_reset`。每侧预留托盘和零件合计 12 μm 的接触偏移，以及 30 μm 的落座漂移余量（原始物料台 1 秒静置试验最大横向漂移 28.43 μm）。启动预热后以及显式复位静置 1 秒后检查各件的槽位、落座高度和倾角；发现失位时，将该件恢复到名义槽中心并重新静置 1 秒；复检仍有异常即拒绝开始该段。原抽样偏差和首次检查值写入 `centered_after_settling`，实际入段偏差记为零。报告保留检查计数及失位件路径。这些量记录摆料来源，不参与观测。

新录制的 v4 会话在每个物理步对两腕共 12 通道的量程限制及量化后读数施加 10 Hz 一阶低通，然后在相机时刻采样。首个物理读数初始化滤波状态，开始新段时信号连续。API 中 `wrench` 与录制器采用同一滤波结果，`raw_wrench` 保留关节反力。数据契约的 `forceModel.lowpass` 记录了该方法；续录历史会话沿用其原契约。截止频率依据交接说明，实机阶次及延迟仍需测量。

## 脚本专家批量采集

方轴槽内插装（T3）在 kj-ubuntu 的项目根目录运行。脚本从现场景获取方轴和方孔块的真实位姿，驱动关节完成取料、搬运、对孔和插入。显微整幅相机保持 60° 仰角、105° 方位，观察 KZ 装配座。五路图像以 30 Hz 同步录制。真实位姿和阶段标签写入每条原始记录的 `expert.jsonl`，训练观测包含相机、关节状态和力觉。

### 单条试采与续采

在 Bash 中执行以下命令。计划文件给出了每个种子的凹槽、档位和重试安排。接触回放文件记录了 F2-3 夹取标定时使用的 1,920 Hz 物理步频、单指驱动力上限和指尖接触参数。不同档位仍需分别验证整条插装轨迹。

```bash
cd ~/Projects/MicroManiURDF
square_args=(--schedule config/square_collection_schedule.json
             --grip-replay config/square_contact_replay_reference.json)
python3 scripts/record_square_pilots.py "${square_args[@]}" \
  --session outputs/collection/T3_fixed_tier_pilots --level 1 --seed 30000 --count 1 --resume
```

每次尝试保存在 `<session>/<seed>/attempt_XXXX/`。`trial/pickup.json` 记录夹取和提升结果，`trial/quality.json` 记录整条轨迹的检查结果，`engine.physics.json` 记录物理引擎退出状态。一次夹取通过后，仍须完成插入、松爪和回位。失败时查看 `fail_reasons` 及对应帧，修复后重跑原命令。`--resume` 保留失败现场，在新的尝试目录重试同一种子，跳过已验证通过的同类试次。

### 正式采集与批次导出

三档试采通过后，每批安排 25 个种子。首批从 30000 开始，后续各批的起始种子依次增加 25。`--formal` 将完整通过的轨迹标为 `success`。物理失败保留为 `failure`，同一种子的试采成功记录也需要按正式模式重新录制。T4 方轴拔出的 200 个种子已排程，目前还在核对 KZ 处双手同时操作的间距。

```bash
batch=datasets/raw/sim_T3_b01
python3 scripts/record_square_pilots.py "${square_args[@]}" \
  --session "$batch" --seed 30000 --count 25 --formal --resume
```

本批录制结束后，在同一 Bash 会话汇总已保存的试次。核对报告中的正式成功数、失败原因及各档位数。视频导出会重新加载数据，逐帧比对数值观测和动作，并解码五路图像。原始帧与传感器的对应关系保存在每条试次的 `raw/episode_000000/frames.jsonl` 中。

```bash
trials=()
raw=()
for quality in "$batch"/*/attempt_*/trial/quality.json; do
  [[ -f "$quality" ]] || continue
  trials+=("${quality%/quality.json}")
  raw+=("${quality%/quality.json}/raw")
done
python3 scripts/report_square_batch.py --out outputs/collection/T3/batch_01 "${trials[@]}" &&
.venv-lerobot/bin/python isaacsim_tools/micromani_export_session.py "${raw[@]}" \
  --out datasets/lerobot/sim_v4_T3_b01 --repo-id local/sim_v4_T3_b01
```

正式批次录齐 25 个种子后，报告按已保存的正式尝试计算成功率、失败原因占比和接触不可信比例。触发采集说明第 10.3 节停止条件时，汇总命令会先写出报告，再以非零状态退出。

批次报告生成后，运行 `.venv-lerobot/bin/python isaacsim_tools/micromani_square_review.py --batch outputs/collection/T3/batch_01/report.json outputs/collection/T3/batch_01/keyframes`。程序按批号从正式成功示范中随机抽取三条，每条保存五张同步关键帧拼图。抽中的示范编号和各图对应的帧号分别见 `selection.json` 和每条示范的 `keyframes.json`。

单独核查一次试采时，运行 `.venv-lerobot/bin/python isaacsim_tools/micromani_square_review.py <单条试次的raw目录> <新的图片输出目录>`。它会按实际发生的阶段抽取五路同步图，可查看夹紧时指尖位置、接触前对准、插入完成和结束状态。批次结果和逐帧回读结果分别见 `report.json` 和导出目录中的 `micromani_validation.json`。

方轴试采将腕力相对接触前基线持续上升到 0.05 N（至少 1/30 s）作为退回信号，达到 0.5 N 立即触发上限检查。带偏差探孔后，只有同时记录到力触发、实际抬升、重新对准和再次入孔，才计为力触发纠偏。仅由预测间隙触发的退回单独统计。
