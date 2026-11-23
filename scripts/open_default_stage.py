"""Open the configured project scene from the Isaac Sim desktop launcher."""
import asyncio
from pathlib import Path
import sys

import omni.usd

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'isaacsim_tools'))
from micromani_lerobot_schema import STAGE_PATH

async def open_scene():
    ok, error = await omni.usd.get_context().open_stage_async(STAGE_PATH)
    if not ok:
        raise RuntimeError(f'Cannot open {STAGE_PATH}: {error}')

asyncio.ensure_future(open_scene())
