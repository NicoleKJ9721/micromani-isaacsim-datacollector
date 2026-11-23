# MicroManiURDF Isaac Sim Data Collector

[![Isaac Sim preview of the two grippers picking up and assembling the parts](docs/media/synchronized-assembly-preview.gif)](docs/media/synchronized-assembly.mp4?raw=1)

[Watch the full simulation (MP4, 1:29)](docs/media/synchronized-assembly.mp4?raw=1). The two grippers pick up the gold cavity and sleeve together, turn them horizontal, and align them for insertion. The recording shows all three camera views and the wrist and fingertip forces. [Controller and verification](examples/synchronized_assembly/README.md).

This repository contains the MicroMani bimanual micromanipulator URDF assets, Isaac Sim setup scripts, a lightweight Isaac Sim extension, and a LeRobot-compatible virtual operation data collection pipeline.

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

## Latest local platform update

See [2026-11-10 status and limitations](docs/LOCAL_PROGRESS_20261110.md),
[public control/sensor API](docs/SIM_API.md), and
[three-camera monitor](docs/CAMERA_MONITOR.md).
The assembly workflow is experimental; complete repeatable assembly is not yet verified.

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

## Current Verified Build And Data Retest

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
