# CORDA — Cooperative Optimization for Reconfigurable Dynamic Aerial-manipulation

A framework for the coordinated control of multi-UAV systems carrying a cable-suspended
payload. The core contribution is a real-time optimizer that reshapes the formation
geometry — parameterized by cone angle, elliptical deformation and attitude — to satisfy
the 6-DoF wrench requirements of the payload while minimizing energy waste and keeping
the system well conditioned.

MSc thesis, Sapienza University of Rome — Artificial Intelligence and Robotics.

<p align="center">
  <img src="media/corda_sloshing_test.gif" width="520" alt="Multi-UAV formation carrying a cable-suspended payload under wind and liquid sloshing (2× speed)">
  <br><em>Multi-UAV formation carrying a cable-suspended payload under wind and liquid sloshing (2× speed)</em>
</p>

## The problem

A formation of drones connected to a payload by motorized cables (winches) has to:

- control the payload's position and orientation in 6 DoF, independently of the attitude
  of the individual aircraft;
- stay stable under disturbances — wind, and the parasitic forces of a liquid sloshing
  inside its container;
- adapt to payloads of different shapes and to a varying number of drones.

Cables complicate this: they can only pull, never push, so every solution has to keep
all tensions positive and within the physical limits of the winches.

## Approach

### Multibody simulation

A 6-DoF rigid payload with Euler-angle attitude kinematics (ZYX convention),
unilaterally constrained cables, and sloshing modeled as a prescribed oscillating
disturbance on the liquid's center of mass. Written from scratch — the only
dependencies are NumPy, SciPy and Matplotlib.

### Tension allocation

Distributing the required wrench across the cables is posed as a constrained
least-squares problem:

```
vec_T* = argmin (1/2) ||vec_T||²
s.t.    A @ vec_T = W_req            (6-DoF equilibrium)
        T_min <= vec_T_i <= T_max    (physical cable limits)
```

Solved with a fast path / fallback structure: unconstrained least squares first, which is
cheap and usually feasible, falling back to bounded-variable least squares (BVLS) only
when a bound is actually active.

### Formation reconfiguration

Above the allocator, a bounded scalar search over the formation's cone angle minimizes a
multi-term cost function. Alongside the expected terms — tension magnitude, barrier
functions, reference tracking, smoothness, force and moment residuals — the cost includes
the **condition number of the tension allocation matrix**.

That term is the point of the method: the geometry the optimizer selects is not simply
the most energy-efficient one, but the one that leaves the tension allocation problem
best conditioned, and therefore least sensitive to disturbance and numerical error.

## Generality

The implementation is parameterized by the number of drones `N` rather than hard-coded,
so the same code runs formations from 4 to 7+ drones, with cylindrical and
non-cylindrical payloads, and supports reconfiguration in flight.

## Repository contents

| Path | Description |
|---|---|
| `main.py` | Entry point: runs a mission end to end |
| `physics.py` | Multibody dynamics, cable constraints, sloshing disturbance model |
| `formation.py` | Tension allocation (`solve_tensions`) and cone-angle optimization |
| `controls.py` | Payload and per-drone PID control with active damping |
| `mission.py` | Mission definition and trajectory sequencing |
| `parameters.py` | Physical and controller parameters |
| `system_simulation.py` | Simulation loop and integration |
| `analysis/` | Post-processing and plots |
| `phases/` | Mission phase definitions |
| `report/` | Thesis report |

## Getting started

```bash
pip install -r requirements.txt
python main.py
```

## Prior work

An earlier exploration of the same problem in MATLAB, covering cooperative lifting with
2 to 5 quadrotors and a static-obstacle case, is available at
[Multi-Quadrotor-Payload-Transport](https://github.com/SimoneSangiorgio/Multi-Quadrotor-Payload-Transport).

## Stack

Python (NumPy, SciPy, Matplotlib) · constrained optimization (BVLS, bounded scalar
search) · multibody simulation · feedback-feedforward PID control
