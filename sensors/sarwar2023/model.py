"""Sarwar 2023 taxel: geometry from sarwar2023.xml plus springs and dampers from params.yaml."""
from pathlib import Path

import mujoco
import yaml

HERE = Path(__file__).parent
BODIES = ["center", "pad_E1", "pad_E2", "pad_E3", "pad_E4"]


def build():
    return make_spec().compile()


def make_spec():
    """Like build(), but not compiled yet, so a test can add bodies (e.g. a press plate)."""
    params = yaml.safe_load((HERE / "params.yaml").read_text())
    if params["k_coupling"] != 0:
        raise NotImplementedError("coupling between bodies is not modelled yet")

    spec = mujoco.MjSpec.from_file(str(HERE / "sarwar2023.xml"))
    spec.option.timestep = params["timestep"]
    spec.option.cone = {"elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
                        "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL}[params["cone"]]
    spec.option.noslip_iterations = params["noslip_iterations"]
    m = params["damping_mass"]

    for body in BODIES:
        # Both sides of a contact need it: MuJoCo averages the solref of the two geoms.
        spec.geom("skin_" + body.removeprefix("pad_")).solref = [params["contact_timeconst"], 1]
        share = params["share"]["center" if body == "center" else "pad"]
        for axis in "xyz":
            k = share * (params["k_normal"] if axis == "z" else params["k_shear"])
            joint = spec.joint(f"{body}_{axis}")
            joint.stiffness = [k, 0, 0]   # linear spring; the other two terms are nonlinear
            joint.damping = [2 * (k * m) ** 0.5, 0, 0]

    return spec
