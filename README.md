# MORPHO-LOOP v2.0

[![Verify MORPHO-LOOP](https://github.com/subratsahu3/morpho-loop/actions/workflows/verify.yml/badge.svg)](https://github.com/subratsahu3/morpho-loop/actions/workflows/verify.yml)
[![Live Demo](https://img.shields.io/badge/Live%20Demo-GitHub%20Pages-22d3ee?logo=github)](https://subratsahu3.github.io/morpho-loop/)
[![License: MIT](https://img.shields.io/badge/License-MIT-34d399.svg)](LICENSE)
![Tech](https://img.shields.io/badge/Stack-HTML5%20Canvas%20%7C%20Python%20%7C%20ESP32--S3%20%7C%20MuJoCo-38bdf8)

**Zero-Camera, Decentralized, Self-Healing Swarm Tensegrity Soft Robot Simulator**

**Live Site:** https://subratsahu3.github.io/morpho-loop/

A closed-loop soft robot with 12 actuated nodes and **no central planner, no wheels, no cameras, and no rigid gearboxes**. Every node runs an independent Kuramoto Central Pattern Generator (CPG) coupled only to its nearest healthy neighbors, enabling real-time shape morphing, swarm coordination (`1–3` bots), payload delivery, and instant self-healing when actuators are severed.

## What Makes It Out-of-the-Box?

1. **Zero-Coordinator Fault Tolerance:** Click any node in the live simulator to sever it. Adjacent healthy nodes automatically skip over the dead node with doubled phase offset (`2·Δφ`), re-synchronizing the traveling wave in milliseconds without a reboot or central planner.
2. **Emergent Morphological Switching:** One physical body seamlessly morphs between:
   - **ROLL** — Peristaltic traveling wave locomotion
   - **CRAWL** — Flattened low-profile inchworm for narrow tunnels
   - **BRIDGE** — High-tension rigid span to cross gaps/chasm drop-offs
   - **GRASP** — Tactile wrapping around unknown payloads
   - **AUTO** — Zero-camera proprioceptive adaptation (detects ceiling clearance, drop-offs, and payloads using only contact/strain feedback)
3. **Live Engineering Telemetry:** Real-time Kuramoto unit-circle phase oscilloscope, Order Parameter `R(t)` convergence sparkline, strain heatmap, and kinetic/elastic energy readouts.

## Control Math

Each healthy node `i` evolves its local oscillator phase `θ_i` using neighbor-hopping Kuramoto coupling:

```text
dθ_i/dt = ω_i * (1 - α · c_i) + K * Σ_{j ∈ N_alive(i)} sin(θ_j - θ_i - Δφ_ij)
```

- `c_i ∈ [0, 1]`: local tactile ground-contact force (mechanosensory feedback)
- `N_alive(i)`: nearest surviving clockwise & counter-clockwise node (up to 4 hops)
- `Δφ_ij = dir · hop · (2π / N)`: target traveling-wave phase lag

Synchronization coherence is monitored with the phase-corrected Order Parameter:

```text
R = |(1 / M) * Σ_{i alive} exp(j · (θ_i - i · 2π/N))|
```

## Run the Interactive Simulator

Open `index.html` directly in any modern browser (zero build step, zero CDN dependencies).

- **Click any node** to sever or heal it live
- **Drag** any node, the hub, or the payload crate to pull/fling
- **Space**: pause / resume · **R**: reset

## Verify the Decentralized CPG Math

```bash
python simulate_cpg.py
```

Tests 5 fault scenarios (nominal, single fault, adjacent double fault, opposite double fault, and triple fault) and saves metrics to `cpg_verification.json`.

## Physical Hardware Prototype BOM (~$180)

| Subsystem | Part | Qty | Notes |
| --- | --- | --- | --- |
| Compute / Mesh | ESP32-S3-Zero | 12 | Peer-to-peer ESP-NOW Kuramoto sync (no router/master) |
| Actuation | Micro metal servo winch or Nitinol SMA spring | 12 | Perimeter tendon tension modulation |
| Structure | TPU 95A 3D-printed node pods + carbon flex rods | 12 | Compliant hinge + internal hub spoke |
| Tactile Skin | FSR 402 force-sensitive resistor pads | 12 | Zero-camera contact feedback `c_i` |
| Power | 1S LiPo 450 mAh distributed cells | 6 | Paired bus around ring for mass balance |
