"""Only these continuous, bounded parameters may vary. No safety parameters."""

import re

# key: (baseline, lower, upper); never mutate hardware/safety parameters.
LAYERS = {
    "pd": {
        "hip": (38.4, 28, 48),
        "thigh": (38.4, 28, 48),
        "calf": (57.6, 42, 72),
        "kd": (2.2, 1.6, 2.7),
    },
    "wbc": {
        "swing_kp": (500, 330, 580),
        "swing_kd": (45, 33, 52),
        "normal": (0.4, 0.18, 0.65),
        "continuity": (2.0, 0.8, 4.0),
        "base": (1.0, 0.7, 1.6),
    },
    "mpc": {
        "qx": (100, 40, 135),
        "qy": (20, 15, 65),
        "qz": (2000, 1600, 2700),
        "pitch": (1600, 800, 1900),
        "roll": (900, 550, 1200),
        "r_scale": (1.0, 0.7, 1.4),
    },
    "handoff": {
        "preview": (0.0, 0.0, 0.04),
        "force_rate": (0.0, 0.0, 0.4),
        "phase_tau": (0.0, 0.0, 4.0),
        "curve": (0.0, 0.0, 1.0),
    },
    "transfer": {"overlap": (0.05, 0.045, 0.065), "ramp_fraction": (0.8, 0.6, 0.95)},
}
# Small cross-layer search with fixed overlap, height and Raibert.
LAYERS["joint"] = {
    key: LAYERS[layer][key]
    for layer, keys in (("pd", ("calf", "kd")), ("wbc", ("normal", "continuity")), ("mpc", ("qx", "qy")))
    for key in keys
}
KEYS = {
    "hip": "wbc_hip_stiffness",
    "thigh": "wbc_joint_stiffness",
    "calf": "wbc_calf_stiffness",
    "kd": "wbc_joint_damping",
    "normal": "wbc_contact_normal_force_weight",
    "continuity": "wbc_support_torque_continuity_weight",
    "overlap": "trot_double_support_s",
    "preview": "wbc_handoff_preview_s",
    "force_rate": "wbc_handoff_force_rate_weight",
    "phase_tau": "wbc_handoff_torque_weight",
    "curve": "wbc_handoff_curve_blend",
}
TASK = {
    "swing_kp": ("swingLegTask", "kp"),
    "swing_kd": ("swingLegTask", "kd"),
    "base": ("weight", "baseAccel"),
    "r_scale": ("R", "scaling"),
    **{
        key: ("Q", f"({i},{i})")
        for key, i in zip(("qx", "qy", "qz", "pitch", "roll"), (0, 1, 8, 10, 11))
    },
}


def render(p, text, values):
    patch = {}
    limits = {k: v for layer in LAYERS.values() for k, v in layer.items()}
    if values.keys() - limits.keys():
        raise ValueError("non-tunable parameter requested")
    for key, (default, lo, hi) in limits.items():
        value = float(values.get(key, default))
        if not lo <= value <= hi:
            raise ValueError(f"{key} out of bounds")
        if key in KEYS:
            if p[KEYS[key]] != default:
                raise ValueError(f"{key} baseline drift")
            if key in values:
                patch[KEYS[key]] = value
        elif key in TASK:
            block, name = TASK[key]
            factor = 0.001 if key == "r_scale" else 1.0
            start = re.search(rf"(?m)^{block}\s*\{{", text).end()
            stop = text.index("}", start)
            field = re.compile(rf"(?m)^[ \t]*{re.escape(name)}[ \t]+([0-9.eE+-]+)")
            (match,) = field.finditer(text, start, stop)
            if float(match[1]) != default * factor:
                raise ValueError(f"{key} task baseline drift")
            if key in values:
                text = text[: match.start(1)] + f"{value * factor:.12g}" + text[match.end(1) :]
    if not re.search(r"(?m)^\s*swingHeight\s+0\.10\s", text) or p["wbc_contact_force_ramp_s"] != 0.04:
        raise ValueError("swing/transfer baseline drift")
    if "overlap" in values or "ramp_fraction" in values:
        patch["wbc_contact_force_ramp_s"] = patch.get("trot_double_support_s", 0.05) * float(
            values.get("ramp_fraction", 0.8)
        )
    p.update(patch)
    return text
