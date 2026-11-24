"""Capacitance model of the Sarwar 2023 taxel, computed from the skin displacements."""

ELECTRODES = ["E1", "E2", "E3", "E4"]

# Moving towards the centre increases overlap. For each electrode: sign and axis of that move.
INWARD = {"E1": (-1, "x"), "E3": (+1, "x"), "E2": (+1, "y"), "E4": (-1, "y")}


def pad_position(data, name):
    """x, y, z of the skin body that carries electrode `name` [m]."""
    return {axis: data.joint(f"pad_{name}_{axis}").qpos[0] for axis in "xyz"}


def displacements(data, rest):
    """Per electrode: (lam, eta) in metres.
    lam = shear towards the centre (+ = more overlap), eta = press (+ = gap smaller)."""
    out = {}
    for name in ELECTRODES:
        now = pad_position(data, name)
        sign, axis = INWARD[name]
        lam = sign * (now[axis] - rest[name][axis])
        eta = -(now["z"] - rest[name]["z"])
        out[name] = (lam, eta)
    return out


def capacitances(disp, p):
    """C1..C4 [F] from (lam, eta) per electrode; p = the 'capacitance' section of params.yaml."""
    C = {}
    for name, (lam, eta) in disp.items():
        overlap = (p["L_eff"] + lam) / p["L_eff"]   # >1 when the electrode slides inwards
        gap = p["gap"] / (p["gap"] - eta)           # >1 when the gap gets smaller
        C[name] = p["C_parasitic"] + (p["C0"][name] - p["C_parasitic"]) * overlap * gap
    return C


def signals(C, C0):
    """Sarwar 2023 Eq. 1-3 without the 1/(eps*W) factor. N: pressing (= eta/d);
    SX, SY [F]: shear, sign flipped from the paper so that +x / +y shear gives a positive value."""
    N = sum(C[n] - C0[n] for n in C) / sum(C.values())
    SX = (C0["E1"] * C["E3"] - C0["E3"] * C["E1"]) / (C["E1"] + C["E3"])
    SY = (C0["E4"] * C["E2"] - C0["E2"] * C["E4"]) / (C["E2"] + C["E4"])
    return N, SX, SY
