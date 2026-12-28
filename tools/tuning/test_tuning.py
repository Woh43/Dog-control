"""Offline contract tests. No ROS graph or hardware."""

import json
import tempfile
import unittest
from concurrent.futures import Future
from itertools import pairwise
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from mj import model
from parameters import render
from report import compare_engines
from score import (
    feet,
    load_metrics,
    mirror_errors,
    reference_metrics,
    score,
    transition_metrics,
)
from trial import DESC, DOG, NODE, baseline, environment, motors, scenario
from tune import aggregate, dispatch


class Tuning(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.cfg = baseline()
        self.p = self.cfg[NODE]["ros__parameters"]
        self.task = (DOG / "config/nmpc/task.info").read_text()

    def test_handoff_and_reference_mapping(self):
        values = {"preview": 0.02, "force_rate": 0.12, "phase_tau": 2.0, "curve": 0.65}
        self.assertEqual(render(self.p, self.task, values), self.task)
        self.assertEqual(self.p["wbc_handoff_preview_s"], 0.02)
        for key in values:
            with self.assertRaises(ValueError):
                render(baseline()[NODE]["ros__parameters"], self.task, {key: -1})
        q = np.arange(12)[None, :] + np.arange(4)[:, None] * 0.008
        model = q[:, [3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8]]
        r = reference_metrics(
            np.arange(4) * 0.004, np.full(4, 6), np.ones(4), q, np.full_like(q, 2), model
        )
        self.assertAlmostEqual(r["policy_to_command_rms_rad"], 0.0)
        self.assertAlmostEqual(r["command_velocity_residual_rms_rad_s"], 0.0)

    def test_simulation_only(self):
        self.assertEqual(self.p["hardware_mode"], "fortress_hybrid")
        for key in (
            "use_sim_time",
            "simulation_control_trace",
            "legacy_joy_layout",
            "raibert_foot_placement",
            "smooth_swing_xy",
            "stop_contact_transfer",
            "posture_recovery",
            "stop_height_recovery",
        ):
            self.assertTrue(self.p[key])
        self.assertFalse(self.p["use_sim_ground_truth"])
        self.assertTrue(self.p["fault_on_effort_limit"])
        self.assertEqual(self.p["trot_exit_dwell_s"], 0.75)
        self.assertEqual(self.p["mpc_solver_threads"], 3)
        for domain in [79, 121]:
            with self.assertRaises(ValueError):
                environment(self.path, domain)
        self.assertEqual(environment(self.path, 99)["ROS_LOCALHOST_ONLY"], "1")

    def test_parameter_whitelist(self):
        self.assertEqual(render(self.p, self.task, {}), self.task)
        for invalid in (
            {"kd": -1},
            {"hip": float("nan")},
            {"hardware_mode": "real"},
            {"max_consecutive_wbc_failures": 10},
        ):
            with self.assertRaises(ValueError):
                render(self.p, self.task, invalid)
        task = render(
            self.p,
            self.task,
            {
                "thigh": 32,
                "overlap": 0.06,
                "ramp_fraction": 0.7,
                "swing_kp": 350,
                "qx": 64,
                "r_scale": 1.25,
                "base": 1.2,
            },
        )
        self.assertAlmostEqual(self.p["wbc_contact_force_ramp_s"], 0.042)
        self.assertEqual(self.p["wbc_joint_stiffness"], 32.0)
        self.assertEqual(self.p["stand_up_leg_kp"], 200)
        self.assertIn("(0,0)   64 ", task)
        self.assertIn("scaling 0.00125 ", task)
        self.assertIn("kp                     350 ", task)
        self.assertIn("baseAccel               1.2 ", task)

    def test_model_geometry_and_signs(self):
        m = mujoco.MjModel.from_xml_string(model())
        d = mujoco.MjData(m)
        urdf = ET.parse(DESC / "custom_dog_gazebo_point_foot.urdf")
        expected = sum(float(v.get("value")) for v in urdf.findall("link/inertial/mass"))
        self.assertAlmostEqual(m.body_mass.sum(), expected)
        self.assertEqual((m.nq, m.nv, m.nsensordata), (19, 18, 6))
        for i, name in enumerate(self.p["joints"]):
            self.assertEqual(m.joint(name).qposadr[0], i + 7)
            self.assertAlmostEqual(m.joint(name).user[0], [23.7, 23.7, 45][i % 3])
        q = np.array(self.p["nominal_joint_positions"]) + np.linspace(-0.18, 0.18, 12)
        d.qpos[7:] = q
        mujoco.mj_forward(m, d)
        foot, knee = feet(q)
        for i, leg in enumerate(("FR", "FL", "RR", "RL")):
            for suffix, point in [("_foot", foot), ("_calf", knee)]:
                np.testing.assert_allclose(
                    d.body(leg + suffix).xpos - d.body("base").xpos, point[0, i], atol=1e-8
                )

    def test_matched_perturbations(self):
        self.assertEqual(motors(17), motors(17))
        self.assertEqual(motors(0)["delay_ms"], 5)
        self.assertEqual(motors(0)["coulomb"], [0.0, 0.0, 0.45] * 4)
        self.assertEqual(len(set(motors(17)["viscous"][2::3])), 4)
        self.assertTrue(all(x == 0 for i, x in enumerate(motors(17)["coulomb"]) if i % 3 != 2))

    def test_scenarios(self):
        for name in ("short", "side", "side_right", "mixed"):
            folder = scenario(self.path / name, name)
            frames = json.loads((folder / "joy.json").read_text())
            self.assertTrue(all(not any(buttons) for _, _, buttons in frames))
            self.assertEqual(frames[-1][1], [0.0, 0.0, -1.0, 0.0, 0.0, -1.0])
            self.assertTrue(all(a[0] < b[0] for a, b in pairwise(frames)))

    def test_matching_stance_phase_and_cache(self):
        a, b = (environment(self.path, d, seed=17) for d in (96, 97))
        self.assertEqual(a["CUSTOM_DOG_TUNING_START_MS"], "6360")
        self.assertEqual(a["CUSTOM_DOG_TUNING_START_MS"], b["CUSTOM_DOG_TUNING_START_MS"])
        self.assertEqual(a["CUSTOM_DOG_TUNING_CACHE"], "1")
        self.assertNotEqual(a["IGN_PARTITION"], b["IGN_PARTITION"])

    def test_opposite_order_and_symmetry(self):
        def first(name):
            return json.loads((scenario(self.path / name, name) / "joy.json").read_text())[0][1][0]

        self.assertAlmostEqual(first("side"), -first("side_right"))
        segments = [{"target": [0.0, v, 0.0], "actual": [0.0, v, 0.0]} for v in (0.3, -0.3)]
        self.assertAlmostEqual(mirror_errors(segments)["speed_gap_mps"], 0.0)
        segments[1]["actual"] = [0.02, -0.20, -0.1]
        metrics = mirror_errors(segments[::-1])
        self.assertAlmostEqual(metrics["speed_gap_mps"], 0.10)
        self.assertAlmostEqual(metrics["longitudinal_drift_mps"], 0.01)
        segments[0]["target"][0] = 0.3
        self.assertIsNone(mirror_errors(segments))

    def test_qp_support_proxy(self):
        forces = np.full((5, 4), 15.15 * 9.81 / 4)
        np.testing.assert_allclose(load_metrics(forces), [0.0, 0.5])
        forces[:, 2:] = 0.0
        np.testing.assert_allclose(load_metrics(forces), [0.5, 0.0])

    def test_paired_gaps_and_failures(self):
        gz = {
            "directory": "validation-0-gazebo-0-0",
            "scenario": "custom",
            "engine": "gazebo",
            "seed": 0,
            "imu": None,
            "parameters": {},
            "passed": True,
            "physics_motion_peak": 0.5,
        }
        mj = dict(gz, engine="mujoco", directory="validation-0-mujoco-0-0", physics_motion_peak=0.8)
        self.assertAlmostEqual(compare_engines([mj, gz])[0]["physics_motion_peak"], 0.3)
        mj.update(passed=False, error="FAULT")
        self.assertFalse(compare_engines([gz, mj])[0]["passed"])
        mj.update(parameters={"kd": 2.0})
        with self.assertRaises(ValueError):
            compare_engines([gz, mj])

    def test_dispatch_refills_free_domain_in_original_index_order(self):
        # One deliberately slow job. The other slot must drain its queue
        # without ever re-leasing the busy job's ROS domain.
        blocked = Future()
        calls = []

        def submit(fn, number, engine, scenario, domain, imu):
            calls.append((number, domain))
            if number == 1:
                return blocked
            future = Future()
            future.set_result(number)
            return future

        jobs = [(0, "mujoco", "short"), (1, "gazebo", "side"), (2, "mujoco", "mixed")]
        with patch("tune.evaluate") as pool:
            pool.submit.side_effect = submit
            it = dispatch(pool, jobs, 100, 2, None)
            self.assertEqual(next(it), (2, 2))
            self.assertEqual(calls, [(1, 100), (2, 101), (0, 101)])
            blocked.set_result(1)
            self.assertEqual(sorted(it), [(0, 0), (1, 1)])

    def test_wbc_boundary_and_preceding_jump_are_distinct(self):
        t = np.arange(30) * 0.004
        mode = np.where(t < 0.060, 6, 15)
        ff = np.zeros((30, 12))
        ff[13:15, 6] = 14.0
        ff[15:, 6] = 8.0
        qp = np.zeros((30, 4))
        worst = transition_metrics(t, mode, ff, qp, qp)["worst"]
        self.assertEqual((worst["from"], worst["to"], worst["joint"]), (6, 15, 6))
        self.assertEqual(worst["offset_ms"], -8.0)
        self.assertEqual((worst["jump_nm"], worst["boundary_jump_nm"]), (14.0, 6.0))
        self.assertIsNone(transition_metrics(t, mode * 0, ff, qp, qp))
        t[14:] += 0.004
        self.assertIsNone(transition_metrics(t, mode, ff, qp, qp))

    def test_fault_is_never_ranked(self):
        results = self.path / "results"
        results.mkdir()
        (results / "result.json").write_text('{"passed":false,"error":"FAULT"}')
        rows = [{"passed": True, "cost": x} for x in (1.0, 2.0)]
        self.assertAlmostEqual(aggregate(rows), 1.65)
        self.assertIsNone(aggregate(rows + [score(self.path)]))


if __name__ == "__main__":
    unittest.main()
