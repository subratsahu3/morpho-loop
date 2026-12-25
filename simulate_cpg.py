#!/usr/bin/env python3
"""
MORPHO-LOOP: Decentralized Kuramoto CPG Fault-Tolerance Verification
Stdlib-only script (no NumPy required).

Verifies that the neighbor-hopping Kuramoto oscillator ring converges to
phase-locked traveling wave synchronization (Order Parameter R -> 1.0)
both when healthy and after live single/double actuator node failures.
"""

import json
import math
import random
from pathlib import Path


def order_parameter(theta, alive, target_lag):
    sx = 0.0
    sy = 0.0
    cnt = 0
    for i, (th, ok) in enumerate(zip(theta, alive)):
        if not ok:
            continue
        phi = th - i * target_lag
        sx += math.cos(phi)
        sy += math.sin(phi)
        cnt += 1
    if cnt == 0:
        return 0.0
    return math.hypot(sx, sy) / cnt


def simulate(n=12, omega=4.2, coupling=5.5, dt=0.01, steps=800, fault_steps=None, seed=42):
    rng = random.Random(seed)
    target_lag = (2.0 * math.pi) / n
    # Start from randomized unsynchronized phases
    theta = [rng.uniform(0.0, 2.0 * math.pi) for _ in range(n)]
    alive = [True] * n
    fault_steps = fault_steps or {}

    r_initial = order_parameter(theta, alive, target_lag)
    r_before_fault = None
    r_min_after_fault = 1.0
    recovery_time = None
    fault_fired_at = None

    for step in range(steps):
        if step in fault_steps:
            for idx in fault_steps[step]:
                alive[idx] = False
            # Also apply a phase shock to surviving nodes to test active re-synchronization
            for i in range(n):
                if alive[i]:
                    theta[i] += rng.uniform(-0.8, 0.8)
            fault_fired_at = step
            r_before_fault = order_parameter(theta, alive, target_lag)

        dtheta = [0.0] * n
        for i in range(n):
            if not alive[i]:
                continue
            couple = 0.0
            phi_i = theta[i] - i * target_lag
            for direction in (-1, 1):
                for hop in range(1, 5):
                    j = (i + direction * hop) % n
                    if alive[j]:
                        phi_j = theta[j] - j * target_lag
                        couple += math.sin(phi_j - phi_i)
                        break
            # Weak antipodal chord (prevents metastable twisted states on 1D rings)
            opp = (i + n // 2) % n
            if alive[opp]:
                phi_opp = theta[opp] - opp * target_lag
                couple += 0.45 * math.sin(phi_opp - phi_i)
            dtheta[i] = omega + coupling * couple

        for i in range(n):
            if alive[i]:
                theta[i] = (theta[i] + dtheta[i] * dt) % (2.0 * math.pi)

        r_now = order_parameter(theta, alive, target_lag)
        if fault_fired_at is not None and step > fault_fired_at:
            r_min_after_fault = min(r_min_after_fault, r_now)
            if recovery_time is None and r_now >= 0.95:
                recovery_time = (step - fault_fired_at) * dt

    r_final = order_parameter(theta, alive, target_lag)
    return {
        "nodes_total": n,
        "nodes_alive": sum(alive),
        "r_initial": round(r_initial, 4),
        "r_before_fault": round(r_before_fault, 4) if r_before_fault is not None else None,
        "r_min_after_fault": round(r_min_after_fault, 4) if fault_fired_at is not None else None,
        "r_final": round(r_final, 4),
        "recovery_time_s": round(recovery_time, 3) if recovery_time is not None else None,
        "passed": r_final >= 0.95,
    }


def main():
    scenarios = {
        "nominal_12_nodes": simulate(fault_steps={}),
        "single_fault_node_3": simulate(fault_steps={300: [3]}),
        "adjacent_double_fault_3_4": simulate(fault_steps={300: [3, 4]}),
        "opposite_double_fault_2_8": simulate(fault_steps={300: [2, 8]}),
        "triple_fault_1_5_9": simulate(fault_steps={300: [1, 5, 9]}),
    }

    print("MORPHO-LOOP Kuramoto CPG Fault-Tolerance Verification")
    print("=" * 56)
    all_passed = True
    for name, res in scenarios.items():
        status = "PASS" if res["passed"] else "FAIL"
        all_passed = all_passed and res["passed"]
        print(
            f"[{status}] {name:28s} | alive={res['nodes_alive']:2d}/{res['nodes_total']} "
            f"| R_init={res['r_initial']:.2f} -> R_final={res['r_final']:.4f} "
            f"| rec={res['recovery_time_s']}s"
        )

    out_path = Path(__file__).with_name("cpg_verification.json")
    out_path.write_text(json.dumps(scenarios, indent=2), encoding="utf-8")
    print(f"\nSaved metrics -> {out_path}")
    raise SystemExit(0 if all_passed else 1)


if __name__ == "__main__":
    main()
