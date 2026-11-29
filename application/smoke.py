"""Exercise the installed MuJoCo rollout and offscreen renderer."""

from pathlib import Path

import mujoco
import numpy as np
from mujoco import rollout
from PIL import Image

XML = """<mujoco><worldbody><light pos="0 0 2"/>
<geom type="plane" size="1 1 .1" rgba=".6 .6 .6 1"/>
<body pos="0 0 .15"><freejoint/><geom type="box" size=".04 .04 .04"
rgba=".2 .5 .9 1"/></body></worldbody></mujoco>"""


def main():
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    initial = np.r_[data.time, data.qpos, data.qvel][None, :]
    states, _ = rollout.rollout(model, data, initial, nstep=120)
    if not np.isfinite(states).all() or states[0, -1, 3] >= initial[0, 3]:
        raise ValueError("Expected box to fall under gravity")
    mujoco.mj_setState(model, data, states[0, -1], mujoco.mjtState.mjSTATE_FULLPHYSICS)
    mujoco.mj_forward(model, data)
    path = Path("runs/agent-smoke.jpg")
    path.parent.mkdir(exist_ok=True)
    with mujoco.Renderer(model, 360, 480) as renderer:
        renderer.update_scene(data)
        Image.fromarray(renderer.render()).save(path)
    print(f"MuJoCo {mujoco.__version__}: {states.shape[1]} rollout steps; {path}")


if __name__ == "__main__":
    main()
