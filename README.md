# MicroManiURDF Isaac Sim Data Collector

[![Isaac Sim preview of the two grippers picking up and assembling the parts](docs/media/synchronized-assembly-preview.gif)](docs/media/synchronized-assembly.mp4?raw=1)

[Watch the full simulation (MP4, 1:29)](docs/media/synchronized-assembly.mp4?raw=1). The two grippers pick up the gold cavity and sleeve together, turn them horizontal, and align them for insertion. The recording shows all three camera views and the wrist and fingertip forces. [Controller and verification](examples/synchronized_assembly/README.md).

This repository contains the MicroMani bimanual micromanipulator URDF assets, Isaac Sim setup scripts, a lightweight Isaac Sim extension, and a LeRobot-compatible virtual operation data collection pipeline.

## 采集进度（2026-11-26）

方轴插入方孔（T3）已验收 **3 / 200 条**正式示范。每条从物料台取料开始，经过夹紧、提起、对准和插入，直到松爪、回撤并归位。采集按计划随机选用槽位、零件档位、误差参数和光照。五类任务的总体目标是每类 200 条，目前批量采集已暂停。

| 槽位 | 正式样本编号 | 同步采样帧数（30 FPS） |
| --- | --- | ---: |
| F1-1 | `30000` | 3,060 |
| F2-3 | `30001` | 3,401 |
| F3-1 | `30002` | 2,697 |

每帧包含全局、左腕、右腕、显微全图和显微局部五路图像，以及 14 轴状态与动作、双腕六维力/力矩和夹持力。三条示范均通过物理检查、LeRobot 数据读回和五路视频逐帧核对。训练数据及验收报告保存在采集主机的 `outputs/collection/T3_formal_exports/batch_01/`。仓库提供场景、代码和采集配置。[采集流程](docs/SIM_RECORDING_WORKFLOW.md)

**单条耗时。** 在 RTX 4070 Laptop GPU 上，以 480 Hz 物理步频复测 F1-1，完整采集用时 **12 分 06 秒**，从启动到训练数据验收完成共 **16 分 08 秒**。这次计时复用了编号 `30000` 的任务条件，正式样本数仍为 3 条。这一计时来自原试采。仓库入口已整合相同的求解器配置、异步写帧、边采边编码和逐帧验收，换机步骤见下文。

**并行采集。** 四工位短测已在同一仿真时刻读出 20 路图像。切换一个工位的照明仍会改变相邻工位的画面，下一步是验证光照隔离，再用四条独立的完整装配测量批量耗时。

## 打开最新场景

当前默认场景是 [WLT-000 物料台与 33 个零件](outputs/wlt_tray_20261123/layout.usda)。上方视频展示的是上一版物料台的双臂插装过程。

1. 下载完整仓库。可以解压 GitHub 的 **Code → Download ZIP**，也可以运行以下命令。

   ```bash
   git clone https://github.com/NicoleKJ9721/micromani-isaacsim-datacollector.git
   cd micromani-isaacsim-datacollector
   ```

2. 启动 **Isaac Sim 5.1.0**，选择 **File → Open**，打开仓库中的 `outputs/wlt_tray_20261123/layout.usda`。保留仓库目录结构，以便 USD 加载双臂、零件、碰撞网格和材质纹理。
3. 场景加载后，可在 **Stage** 面板展开 `/World/OperationTable` 查看物料台，展开 `/World/TableParts` 查看金腔、套筒、方轴、方孔块和诊断环。[槽位与尺寸说明](docs/WLT_TRAY_SCENE.md)

在 Linux 上也可以从仓库根目录直接启动。以下命令假设 Isaac Sim 安装在 `~/isaacsim-5.1.0`，其他安装位置请替换脚本路径。

```bash
"$HOME/isaacsim-5.1.0/isaac-sim.sh" --exec "$PWD/scripts/open_default_stage.py"
```

## 换机安装、验证和继续采集（方轴 T3，480 Hz）

### 1. 安装两套运行环境

在带 NVIDIA RTX 显卡的 Linux 工作站上安装与原机相同的 Isaac Sim **5.1.0 工作站版**，按官方说明配置驱动并验证安装。以下示例假设解压到 `~/isaacsim-5.1.0`，可通过 `ISAAC_SIM_ROOT` 指定其他目录。默认 USD 和它依赖的模型、碰撞资产及纹理随 `main` 分支提供。[NVIDIA 工作站安装说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_workstation.html)

在新机准备 Python 3.12（含 `venv`），进入仓库根目录执行。物理仿真使用 Isaac Sim 自带的 `python.sh`；视频导出、读回和验收使用单独的 LeRobot 环境。原机验证版本为 Python 3.12.16、LeRobot 0.7.0 和 PyAV 15.1.0。

```bash
git clone https://github.com/NicoleKJ9721/micromani-isaacsim-datacollector.git
cd micromani-isaacsim-datacollector
export ISAAC_SIM_ROOT="$HOME/isaacsim-5.1.0"
python3.12 -m venv .venv-lerobot
.venv-lerobot/bin/python -m pip install -r requirements-sim.txt 'av==15.1.0'
nvidia-smi
```

### 2. 迁移已有进度并做只读验证

从旧机复制正式训练导出及已验收编号索引。下面的 SSH 地址和旧仓库路径按实际位置替换。三个已验收编号是 `30000`、`30001`、`30002`。如果后来使用下文入口产生了其他正式样本，还应迁移各自的 `formal/<seed>/attempt_*/completed.json`、`training/` 和验收报告，并沿用同一个 `--session` 目录布局。

```bash
OLD_HOST=nkj@192.168.1.10
OLD_REPO=Projects/MicroManiURDF
mkdir -p outputs/collection
rsync -a "$OLD_HOST:$OLD_REPO/outputs/collection/T3_formal_exports" outputs/collection/
rsync -a "$OLD_HOST:$OLD_REPO/outputs/collection/T3_first_three_verified_training_episodes.json" outputs/collection/

.venv-lerobot/bin/python scripts/collect_square_480.py --check --seed 30021
LEROBOT_PYTHON="$PWD/.venv-lerobot/bin/python" bash scripts/run_sim_checks.sh
(
set -e
for seed in 30000 30001 30002; do
  HF_HUB_OFFLINE=1 .venv-lerobot/bin/python scripts/verify_square_training.py \
    "outputs/collection/T3_formal_exports/batch_01/seed_$seed"
done
)
```

`--check` 检查 GPU、Isaac 的 USD 依赖、材质库、视频编码器和可用空间，全程不启动采集。最后一条命令从新目录用 LeRobot 读取首、中、末帧，逐行核对状态、动作和力觉，并完整解码五路视频、核对时间戳；无需访问旧机的原始 PNG。三个编号的预期帧数依次为 **3,060、3,401、2,697**。

### 3. 准备好后，按工作站和编号启动一条

在新机先用 `30000` 做试采，确认五路图像、力觉、物理检查和耗时。下面的命令会启动仿真。没有 `--formal` 的试采写入 `commissioning/`，独立于正式数据。两台机器分配不同的正式编号；旧机暂停的 `30012` 和 `30011` 都应视为占用中。需要跨机重做未完成任务时，从同一编号的取料阶段重新开始。

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
.venv-lerobot/bin/python scripts/collect_square_480.py --record --seed 30000
```

试采验收后，可以用未占用的计划编号开始正式采集，例如 `30021`。入口从计划表读取对应档位和槽位，已在迁移索引或本机同一会话中验收的正式编号会自动跳过。[方轴任务计划表](config/square_collection_schedule.json)

```bash
.venv-lerobot/bin/python scripts/collect_square_480.py --record --formal --seed 30021 \
  --accepted-index outputs/collection/T3_first_three_verified_training_episodes.json
```

结果默认位于 `outputs/collection/T3_gpu480/{commissioning,formal}/<seed>/attempt_*/`，可用 `--session` 改到数据盘。每次重试创建新目录。`trial/active_engine.json` 记录实际求解器和步长，`trial/live_stream_check.json` 记录图像与夹持力检查，`trial/quality.json` 记录装配和碰撞检查。训练数据在 `training/`；完成整段数据读回、逐帧图像比对后才写入 `encoded_rgb.json` 和 `completed.json`。后者给出采集、导出验收和最终完成三个时间点相对启动的秒数。

单条试采原始 PNG 实测约 5–6.3 GB。默认预留 8 GiB 空间，启动时另需 7 GiB 写入余量。运行中若低于预留值会停止采集，可用 `--reserve-gib` 调整。入口保留原图供复核。清理前先确认本次 `completed.json`、`encoded_rgb.json` 和可读的 `training/` 均已落盘。

## What Is Included

- URDF and mesh assets for the bimanual micromanipulator.
- Isaac Sim import/configuration scripts.
- Three camera configuration: left wrist, right wrist, and global camera.
- HKVL-36A six-axis force/torque sensor configuration at both `joint6` centers.
- UDP/TCP control bridge for 14-axis external control.
- PICO-4/OpenXR UDP gateway and Unity sender stub for VR teleoperation.
- LeRobot v3 dataset conversion with visual, state, action, and force/torque observations.
- Isaac Sim extension: `micromani.data_collector`.

## Local simulation recording (AppStation-aligned semantics)

The local recorder now supports operator-side units, explicit gripper calibration,
interactive episode save/discard/resume, simulation-step alignment, multi-episode
LeRobot export, and contract-aware replay. Simulation provenance remains distinct
from physical hardware data; encoder pulses are not fabricated.

See [Local simulation recording workflow](docs/SIM_RECORDING_WORKFLOW.md).
Run `LEROBOT_PYTHON=/path/to/python bash scripts/run_sim_checks.sh` for offline tests.
The historical cloud smoke workflow below remains available separately.

## Local platform notes (2026-11-10)

See [2026-11-10 status and limitations](docs/LOCAL_PROGRESS_20261110.md),
[public control/sensor API](docs/SIM_API.md), and
[three-camera monitor](docs/CAMERA_MONITOR.md).

## Quick Start

Launch Isaac Sim with the extension search path:

```bash
/path/to/isaac-sim.sh --ext-folder /path/to/MicroManiURDF/exts --enable micromani.data_collector
```

Then open `Tools > MicroMani > MicroMani Data Collector`.

See the full guide:

- [Plugin, Configuration, and Data Collection Guide](docs/MICROMANI_ISAACSIM_PLUGIN_AND_DATA_COLLECTION.md)
- [Quality Assessment](docs/QUALITY_ASSESSMENT.md)
- [Cloud Isaac Sim Progress](docs/cloud_isaacsim_progress.md)
- [LeRobot Collection Plan](docs/micromani_lerobot_collection_plan.md)
- [Functional Test Report 2026-07-03](docs/FUNCTIONAL_TEST_REPORT_20260703.md)

Run local delivery checks:

```bash
scripts/run_local_checks.sh
```

## Build and data smoke test (2026-07-03)

- Build report: `outputs/micromani_build_validation_20260703.json`, `build_success=true`
- Data session: `micromani_build_verify_20260703_01`
- Scope: open current primary USD -> initialize articulation physics -> command grippers -> render cameras -> read force/torque -> collect raw data -> convert LeRobot -> replay actions
- Frames: 6
- FPS: 30
- `observation.state`: 14D
- `action`: 14D
- `observation.force_torque`: 12D
- Cameras: three `3x480x640` tensors after LeRobot reload
- Replay: 6 frames sent, 6 ACKs, no replay errors
- Extension: cloud Isaac Sim 5.1 headless button-path smoke test passed
- PICO gateway: local UDP forwarding and cloud plugin start/stop smoke tests passed

## PICO-4 Teleoperation Stub

- Unity sender: `pico4_unity/MicroManiPicoTeleop.cs`
- Gateway: `isaacsim_tools/micromani_pico_gateway.py`
- Default flow: PICO-4 Unity app -> UDP `49100` -> gateway -> Isaac bridge UDP `49010`

## 仿真传感器与控制 API

默认启动同时提供本机 `http://127.0.0.1:49012`，统一读取三路图像、两路六维力/矩、四指接触力并控制双臂。每侧夹爪只有一个同步开合指令。接口与 Python 示例见 [docs/SIM_API.md](docs/SIM_API.md)。

## 动态装配场景

默认启动器使用 [WLT 定型物料台](docs/WLT_TRAY_SCENE.md)（`outputs/wlt_tray_20261123/layout.usda`）。33 个动态零件、TPU夹指摩擦、专用SDF碰撞和连续关节目标轨迹已接入。物理960Hz、传感器30Hz均按仿真时间计；不保证实时30FPS。参数与物理QA边界见 [docs/ASSEMBLY_PHYSICS.md](docs/ASSEMBLY_PHYSICS.md)。材料参数待实测标定，粗抓取保持不等于精密装配验收。
