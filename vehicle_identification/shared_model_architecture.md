# Architecture — Vehicle Model Shared by MAP, MPC, MPPI and the Simulator

> **Goal**: one model, one source of parameters, consumed in different forms by each controller, so that any performance difference comes from the controller and not from the model.
> **Related document**: [identification_test_plan.md](identification_test_plan.md) (where the parameters come from).

---

## 1. Principles

1. **A single source of truth for parameters**: one YAML file per car and per surface. No controller defines its own mass, wheelbase or tires.
2. **A single definition of the equations**: written once, executed by three backends (NumPy, CasADi, JAX).
3. **The simulator uses exactly the same model** as the controllers, plus actuators and delay.
4. **Every derived file is traceable**: the MAP table, raceline and generated acados code carry the hash of the parameters that produced them.
5. **Keep vehicle parameters and controller tuning separate**: mass lives in the shared model; MAP's L₁ distance, the MPC's Q/R weights and MPPI's temperature stay in each controller.
6. **Tests guarantee consistency**, not discipline: the backends are compared automatically on every change.

---

## 2. Code layout

```
arcus_vehicle_model/                  ← Python package + ROS 2 package (ament_python)
├── params/
│   ├── schema.yaml                   ← list of fields, units, plausible bounds
│   ├── arcus_polished-concrete_20261215.yaml
│   ├── arcus_carpet_20261220.yaml
│   └── active.yaml -> arcus_polished-concrete_20261215.yaml
├── arcus_vehicle_model/
│   ├── params.py                     ← loading, validation, hash, conversion to pytree / vector
│   ├── ops.py                        ← NumPy / CasADi / JAX abstraction layer
│   ├── tires.py                      ← linear, simplified Pacejka
│   ├── dynamics.py                   ← point mass, KS, dynamic ST, low-speed blending
│   ├── actuators.py                  ← servo, VESC loop, delay
│   ├── integrators.py                ← Euler, RK4, substeps
│   ├── steady_state.py               ← steady-state solve (MAP table, g-g-v)
│   ├── delay.py                      ← state propagation through the delay
│   └── backends/
│       ├── casadi_model.py           ← CasADi functions + AcadosModel export
│       └── jax_model.py              ← jit / vmap functions for MPPI
├── tools/
│   ├── gen_map_lut.py                ← generates the MAP table
│   ├── gen_speed_profile.py          ← raceline speed profile
│   ├── check_params.py               ← validates a parameter file
│   └── compare_models.py             ← replays recordings through the models
├── msg/ (or a separate arcus_msgs package)
│   └── VehicleState.msg
└── tests/
    ├── test_backend_consistency.py
    ├── test_physical_sanity.py
    ├── test_low_speed.py
    ├── test_regression_bags.py
    └── test_lut_consistency.py
```

The three controllers and the simulator **depend on** `arcus_vehicle_model`; they copy nothing from it.

```
                       ┌──────────────────────────────┐
  Tests T01–T16 ─────► │  params/<car>_<surface>      │
                       └──────────────┬───────────────┘
                                      │
                       ┌──────────────▼───────────────┐
                       │  arcus_vehicle_model         │
                       │  (equations, single source)  │
                       └──┬───────┬───────┬───────┬───┘
            NumPy         │       │       │       │      CasADi
          ┌───────────────┘       │       │       └──────────────┐
          ▼                       ▼       ▼                      ▼
     Simulator             gen_map_lut  gen_speed_profile   MPC (acados)
     (+ actuators,              │             │
        delay)                  ▼             ▼
                           MAP table      raceline ──────► MAP, MPC, MPPI
                                │
                                ▼                  JAX
                               MAP               ──────► MPPI
```

---

## 3. Parameter file

### 3.1 Schema

```yaml
meta:
  vehicle: arcus
  surface: polished-concrete     # one surface = one file
  date: 2026-12-15
  validated: false               # set to true after T15
  validation_report: null        # path + hash of the T15 report
  notes: ""

geometry:
  wheelbase:        {value: 0.330,  unit: m,     source: T01, date: 2026-12-10, std: 0.001}
  lf:               {value: 0.158,  unit: m,     source: T02, ...}
  lr:               {value: 0.172,  unit: m,     source: T02, ...}
  cg_height:        {value: 0.070,  unit: m,     source: T03, ...}
  wheel_radius:     {value: 0.050,  unit: m,     source: T01, ...}
  steer_max:        {value: 0.40,   unit: rad,   source: T06, ...}

inertia:
  mass:             {value: 3.90,   unit: kg,    source: T02, ...}
  Iz:               {value: 0.052,  unit: kg*m^2, source: T04, ...}

actuators:
  steer_tau:        {value: 0.045,  unit: s,     source: T08, ...}
  steer_rate_max:   {value: 3.5,    unit: rad/s, source: T08, ...}
  speed_tau:        {value: 0.12,   unit: s,     source: T09, ...}
  accel_max_table:  {v: [0, 2, 4, 6, 8], a: [6.0, 6.0, 5.0, 3.5, 2.5], unit: m/s^2, source: T10}
  decel_max_table:  {v: [0, 2, 4, 6, 8], a: [-7.0, -7.5, -7.5, -7.0, -6.5], unit: m/s^2, source: T10}
  delay_actuation:  {value: 0.030,  unit: s,     source: T12, ...}
  delay_localization: {value: 0.025, unit: s,    source: T12, ...}

resistance:                         # optional (T11)
  c0: {value: 0.3, unit: m/s^2}
  c1: {value: 0.0, unit: 1/s}
  c2: {value: 0.01, unit: 1/m}

tires:
  model: pacejka_simple            # linear | pacejka_simple
  mu:               {value: 0.85,   source: T13, ...}
  front: {B: 7.4, C: 1.25, D: 0.95, source: T14}   # normalized D: F_y = F_z·D·sin(C·atan(B·α))
  rear:  {B: 9.1, C: 1.30, D: 0.98, source: T14}
  linear_front_Calpha: {value: 8.5, source: T13}   # normalized slope, for the linear model
  linear_rear_Calpha:  {value: 11.0, source: T13}

low_speed_blend:
  v_blend: {value: 1.0, unit: m/s}   # center of the kinematic/dynamic blend
  v_width: {value: 0.3, unit: m/s}   # width of the transition

vesc_interface:                     # used only by the VESC interface node
  speed_to_erpm_gain:   {value: 4614.0, source: T07}
  speed_to_erpm_offset: {value: 0.0,    source: T07}
  steering_table: {cmd: [...], delta: [...], source: T06}
```

The values above are **examples of the format**, not values to use.

### 3.2 Rules

- Every value carries its **provenance** (`source` = test ID, `date`, uncertainty `std` if known). A value estimated without a test is marked `source: estimate`.
- `check_params.py` checks: fields present, units, values within the plausible bounds from `schema.yaml` (e.g. 2 < m < 6 kg), consistency (l_f + l_r = L within 1 mm).
- **Hash**: SHA-256 of the canonical content (sorted keys, excluding `meta.notes`), truncated to 12 characters. This is the identifier of the parameter set everywhere else.
- `active.yaml` is a link to the file used by default; at a competition, the link is switched after T16.
- The parameters under `vesc_interface` belong to the hardware driver, not the model; they live in the same file to keep a single source, but only the VESC node and the simulator read them.

---

## 4. The model

### 4.1 Conventions (everyone must follow them)

| | Definition |
|---|---|
| Frame | World: `map`, ENU. Car: x forward, y left, z up. Positive angles = counter-clockwise (positive steering = left). |
| Reference point | **Center of gravity** for the state; conversion to `base_link` (rear axle) provided by `params.py`. |
| **State** x | `[X, Y, ψ, v_x, v_y, r, δ]` — always in this order, in SI units. |
| **Physical input** u | `[δ̇, a_x]` — steering rate (rad/s) and longitudinal acceleration (m/s²). |
| **Command** u_cmd | `[δ_cmd, v_cmd]` — what is sent to `/drive`. |
| Time | Continuous: ẋ = f(x, u, p). Discrete: x_{k+1} = F(x_k, u_k, p, dt). |

Simpler models use a **subset** of the full state (the point mass and KS ignore v_y and r, or derive them), but the functions always accept and return the full 7-component vector. That way a controller switches model level with a single parameter, without changing its interfaces.

### 4.2 Model levels

| Level | Name | Equations | Consumers |
|---|---|---|---|
| 0 | `point_mass` | a_x² + a_y² ≤ (μg)², envelope a_max(v)/a_min(v) | speed profile |
| 1 | `kinematic` | kinematic bicycle at the CG (with β); v_y and r derived | MAP (fallback), LTV-MPC, MPPI `kinematic`, low-speed sim |
| 2 | `dynamic` | dynamic ST + tires + **blended with level 1 below v_blend** | NMPC, MPPI `dynamic`, sim, MAP table generation |
| + | `actuated` | level 1 or 2 + first-order servo and VESC (input = u_cmd) | sim, T14 fit, MPC/MPPI that optimize u_cmd directly |
| + | delay | command buffer | sim, compensation in the controllers |

### 4.3 Low-speed blending (the same everywhere)

The dynamic model is singular as v_x → 0. Blend **smoothly** (differentiable, so the NMPC can use it):

```
w = 0.5 · (1 + tanh((v_x − v_blend) / v_width))
ẋ = w · f_dynamic(x, u) + (1 − w) · f_kinematic(x, u)
```

with a protected speed `v_x_safe = sqrt(v_x² + ε²)` inside f_dynamic to avoid divisions by zero even when w ≈ 0.

**Forbidden**: `if v < threshold` in the model. It breaks MPC gradients and creates discontinuities in MPPI.

### 4.4 Written once, three backends

The equations are written against a small `ops` layer that exposes each backend's math functions:

```python
# ops.py
class Ops:
    def __init__(self, backend):
        if backend == "numpy":
            import numpy as m
            self.sin, self.cos, self.tan, self.atan, self.atan2 = m.sin, m.cos, m.tan, m.arctan, m.arctan2
            self.tanh, self.sqrt, self.fmin, self.fmax = m.tanh, m.sqrt, m.minimum, m.maximum
            self.stack = lambda xs: m.stack(xs, axis=-1)
        elif backend == "jax":
            import jax.numpy as m
            ...  # same names
            self.stack = lambda xs: m.stack(xs, axis=-1)
        elif backend == "casadi":
            import casadi as m
            self.sin, self.cos, self.tan, self.atan, self.atan2 = m.sin, m.cos, m.tan, m.atan, m.atan2
            self.tanh, self.sqrt, self.fmin, self.fmax = m.tanh, m.sqrt, m.fmin, m.fmax
            self.stack = lambda xs: m.vertcat(*xs)

    def clip(self, x, lo, hi):
        return self.fmin(self.fmax(x, lo), hi)
```

```python
# tires.py
def pacejka_simple(ops, alpha, Fz, B, C, D):
    return Fz * D * ops.sin(C * ops.atan(B * alpha))
```

```python
# dynamics.py (excerpt)
def f_dynamic(ops, x, u, p):
    X, Y, psi, vx, vy, r, delta = x[0], x[1], x[2], x[3], x[4], x[5], x[6]
    ddelta, ax = u[0], u[1]
    vx_s = ops.sqrt(vx * vx + p.eps**2)
    alpha_f = delta - ops.atan((vy + p.lf * r) / vx_s)
    alpha_r = -ops.atan((vy - p.lr * r) / vx_s)
    Fzf = p.m * p.g * p.lr / p.L      # + load transfer if enabled
    Fzr = p.m * p.g * p.lf / p.L
    Fyf = pacejka_simple(ops, alpha_f, Fzf, p.Bf, p.Cf, p.Df * p.mu_scale)
    Fyr = pacejka_simple(ops, alpha_r, Fzr, p.Br, p.Cr, p.Dr * p.mu_scale)
    return ops.stack([
        vx * ops.cos(psi) - vy * ops.sin(psi),
        vx * ops.sin(psi) + vy * ops.cos(psi),
        r,
        ax - (Fyf * ops.sin(delta)) / p.m + vy * r,
        (Fyf * ops.cos(delta) + Fyr) / p.m - vx * r,
        (p.lf * Fyf * ops.cos(delta) - p.lr * Fyr) / p.Iz,
        ddelta,
    ])
```

- No branching, no advanced indexing, no data-dependent Python loops: the same code runs in CasADi (symbolic), JAX (`jit`/`vmap`) and NumPy.
- `p` is a parameter structure: a `namedtuple` of floats (NumPy), a **pytree** (JAX, which lets μ be passed as a variable, including per raceline point), `SX.sym` or floats (CasADi, see §6.2).
- A human reader reads **a single file** to know what the model does.

### 4.5 Integration

- `integrators.py` provides `rk4(f, x, u, p, dt, substeps)`, also written against `ops`.
- **Defaults**: control dt depends on the controller, **substeps of at most 0.02 s** for the dynamic model (it becomes stiff at low speed and with high tire stiffness).
- The MPC can use acados' integrator on the continuous `f` (same equations); the consistency test then compares the discrete predictions, not just `f`.

### 4.6 Actuators and delay

```python
# actuators.py
def actuator_rates(ops, x, u_cmd, p):
    delta, vx = x[6], x[3]
    ddelta = ops.clip((u_cmd[0] - delta) / p.steer_tau, -p.steer_rate_max, p.steer_rate_max)
    ax = ops.clip((u_cmd[1] - vx) / p.speed_tau, p.decel_max(vx), p.accel_max(vx))
    return ops.stack([ddelta, ax])
```

```python
# delay.py
def propagate_through_delay(ops, x_meas, cmd_buffer, p, F):
    """Advance the measured state through commands already sent but not yet applied."""
    for u_cmd, dt in cmd_buffer.since(now - p.delay_total):
        x_meas = F(x_meas, u_cmd, p, dt)
    return x_meas
```

All three controllers call `propagate_through_delay` with **their own compute latency** added to `delay_actuation + delay_localization`.

---

## 5. Shared ROS 2 interfaces

### 5.1 Vehicle state

`arcus_msgs/VehicleState.msg` — published by the state estimator (a single node for everyone):

```
std_msgs/Header header        # timestamp = measurement time, not publication time
float64 x
float64 y
float64 psi
float64 vx
float64 vy                    # estimated; 0 if the estimator does not provide it (vy_valid field)
float64 r
float64 delta                 # last command filtered through the servo model
bool vy_valid
string params_hash
```

### 5.2 Raceline

A single CSV format, read by all three controllers:

```
# params_hash: 3fa9c1e07b2d
# generator: gen_speed_profile.py v1.2
s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2, w_left_m, w_right_m, mu
```

- `mu` allows grip to vary along the track (used by MPPI and by the speed profile).
- `w_left_m`, `w_right_m` are used for the MPC's track constraints and MPPI's wall costs (in addition to the distance field).

### 5.3 Commands and controller selection

- The three controllers publish on `/<name>/drive` (`/map/drive`, `/mpc/drive`, `/mppi/drive`); **`arcus_master`** picks which one goes to `/drive`, as it already does for Pure Pursuit and disparity (see §11.4). Switching happens without restarting the stack.
- At startup, each controller publishes its `params_hash` on `/vehicle_model/hash/<name>` (latched). A monitoring node **refuses the switch** if the hashes of the controllers, the raceline and the estimator differ.

---

## 6. How each controller consumes the model

### 6.1 MAP

**Uses**: the δ(a_lat, v) **table**, generated offline. No equations on board.

**Generation** (`tools/gen_map_lut.py`):
1. Grid: v from 1 to v_max in 0.25 m/s steps; δ from 0 to δ_max in 0.005 rad steps.
2. For each (v, δ), solve the **steady state** of the dynamic model (`steady_state.py`): find (v_y, r) such that v̇_y = 0 and ṙ = 0, with v_x = v fixed. Solve with `casadi.rootfinder` or by simulating until settled (NumPy).
3. a_lat = v · r.
4. For each v, a_lat(δ) increases up to the grip peak: **cut after the peak** and invert → δ(a_lat).
5. Write `map_lut_<hash>.csv` with a header (hash, grid, generator version).

**Cross-check**: compare with the table measured directly in T13 (criterion: difference < 0.02 rad over the covered region). A mismatch points to a tire model problem, which matters for MPC and MPPI too.

**Fallback**: `gen_map_lut.py --level kinematic` generates the table δ = atan(L·a_lat / v²), which gives exactly Pure Pursuit. MAP therefore works from the kinematic phase onward.

**Stays in the MAP package**: the L₁ law (lookahead distance as a function of v), smoothing, longitudinal control.

### 6.2 MPC

**Uses**: `backends/casadi_model.py` → `build_acados_model(params, level)`.

```python
def build_acados_model(params, level="kinematic", actuated=False, runtime_params=("mu_scale",)):
    ops = Ops("casadi")
    x = ca.SX.sym("x", 7)
    u = ca.SX.sym("u", 2)
    p_sym = ca.SX.sym("p", len(runtime_params))
    p = params.as_struct(overrides=dict(zip(runtime_params, ca.vertsplit(p_sym))))
    f = f_kinematic if level == "kinematic" else f_blended
    xdot = f(ops, x, u, p)
    model = AcadosModel()
    model.x, model.u, model.p = x, u, p_sym
    model.f_expl_expr = xdot
    model.name = f"arcus_{level}_{params.hash}"
    return model
```

- **Runtime parameters**: quantities likely to change at a competition (`mu_scale`, possibly front/rear D) are passed as **acados parameters** rather than constants. After T16, the parameters are updated without regenerating or recompiling the C code.
- The model name contains the hash: if the frozen parameters change, the code is regenerated.
- **Kinematic phase**: LTV-MPC (linearization of `f_kinematic` with `ca.jacobian`) with OSQP; or acados with `level="kinematic"`.
- **Stays in the MPC package**: costs, weights, horizon, track constraints, solver choice.

### 6.3 MPPI

**Uses**: `backends/jax_model.py` → `make_rollout_fn(params, level, dt, substeps)`.

```python
def make_rollout_fn(params, level="dynamic", dt=0.1, substeps=5):
    ops = Ops("jax")
    f = f_kinematic if level == "kinematic" else f_blended
    step = partial(rk4, f, dt=dt, substeps=substeps, ops=ops)

    def rollout(x0, U, p):                    # U: (H, 2), p: pytree
        def body(x, u):
            x = step(x, u, p)
            return x, x
        _, xs = jax.lax.scan(body, x0, U)
        return xs                              # (H, 7)

    return jax.jit(jax.vmap(rollout, in_axes=(None, 0, None)))   # over the K samples
```

- `p` is a pytree: μ can be **an array indexed by position along the raceline** without recompilation.
- An `actuated=True` version is available for sampling u_cmd directly; otherwise sample [δ̇, a] as UPenn does, and the actuator model only provides constraints (bounds).
- **Mandatory benchmark** on the Jetson on every model change (see §7): going from `kinematic` to `dynamic` multiplies the cost by roughly 3–5.
- **Stays in the MPPI package**: costs, K, H, λ, Σ, smoothing, distance field, opponents.

### 6.4 Simulator

**Uses**: the NumPy backend (or JAX if the simulator is vectorized), `dynamic` level + `actuated` + delay + sensor noise.

- The default `f1tenth_gym` simulator has its **own parameters and linear tires**. Our dynamics function must be injected into it rather than tuning its parameters by hand. In `arcus-simulation`, `f1tenth_gym` is already vendored in the repository, so it can be modified directly (see §11.3).
- The simulator reads `active.yaml` like everyone else.
- Add **configurable perturbations** (μ ± 15 %, delay ± 10 ms, pose noise) to test how robust the controllers are to an imperfect model: a controller that only works with the exact model will not work on the real car.

### 6.5 Speed profile and raceline

`tools/gen_speed_profile.py`: takes a line (minimum curvature or other), μ(s), a_max(v), a_min(v) → forward/backward pass on the point mass → CSV in the §5.2 format with the hash.

Advanced option: a g-g-v envelope generated by simulating the dynamic model (`steady_state.py`) instead of the friction circle.

### 6.6 Summary

| Consumer | Backend | Level | Form | Parameters changeable on the fly |
|---|---|---|---|---|
| MAP | NumPy (offline) | kinematic → dynamic | CSV table | regeneration (seconds) |
| MPC | CasADi → acados | kinematic → dynamic | generated C code | `mu_scale`, D (acados parameters) |
| MPPI | JAX | kinematic → dynamic | jit function | the whole pytree (including μ(s)) |
| Simulator | NumPy / JAX | dynamic + actuated + delay | function | everything |
| Speed profile | NumPy (offline) | point_mass | CSV | regeneration |
| Identification (T14) | JAX | dynamic + actuated | differentiable function | — (this is what gets fitted) |

---

## 7. Automated tests

| Test | Checks | Threshold |
|---|---|---|
| `test_backend_consistency` | f and F (discrete step) identical in NumPy, CasADi, JAX over 10,000 random in-bounds states/inputs | 1e-9 (f, float64), 1e-6 (F) |
| `test_physical_sanity` | Left/right symmetry; dynamic ≈ kinematic at low speed; understeer of the expected sign; max a_lat ≈ μg; no energy created when coasting | qualitative + tolerances |
| `test_low_speed` | No NaN/inf for v_x ∈ [−0.5, 0.5]; continuity across v_blend | — |
| `test_regression_bags` | 0.5 s / 1 s prediction error on a reference set of recordings (subset of T15) | must not increase by more than 5 % |
| `test_lut_consistency` | Generated vs measured MAP table (T13) | < 0.02 rad |
| `bench_mppi_jetson` | Rollout time for race K, H | < 15 ms (for 40 Hz with margin) |
| `bench_mpc` | acados solve time P95 | < 10 ms |
| `check_params` | Schema, units, bounds, consistency | — |

The tests run in CI on every proposed change to `arcus_vehicle_model`; the Jetson benchmarks are run by hand before each release.

---

## 8. Versioning and team organization

### 8.1 Roles

- **Model owner** (1 person): the `arcus_vehicle_model` package, identification campaigns, parameter releases. The only person who changes `dynamics.py` and `tires.py` without cross-team review.
- **Controller teams** (MAP, MPC, MPPI): consume **released versions** of the model, never the working branch.

### 8.2 Releasing a parameter set

1. The model owner adds the file `params/<car>_<surface>_<date>.yaml`, with the test reports.
2. The §7 tests pass.
3. T15 validated → `validated: true`.
4. Git tag `model-vX.Y` + parameter hash in the release notes.
5. The controller teams update their dependency, regenerate their derived files and rerun their non-regression tests.

### 8.3 Changing the equations

A change to `dynamics.py`, `tires.py` or `actuators.py` (not just parameters):
- requires review by at least one member of each controller team;
- must show on `test_regression_bags` that prediction improves;
- bumps the model's major version.

### 8.4 At a competition

1. T16 on the new surface → new parameter file.
2. `active.yaml` points to it.
3. Regenerate: MAP table, speed profile (seconds).
4. MPC: update the runtime parameters (no recompilation if only μ / D change).
5. MPPI: reload the pytree.
6. Check that all hashes match (monitoring node).

---

## 9. Controller comparison bench

To compare MAP, MPC and MPPI fairly:

- **Same inputs**: same raceline, same estimator, same parameter hash, same VESC interface.
- **Same scenarios**: in simulation (reference track, nominal then perturbed μ, nominal delay then +10 ms), then on the real car (same track, same battery, same day).
- **Same metrics** (a single `evaluate_run.py` script):

| Metric | Definition |
|---|---|
| Lap time | mean and best over 10 laps |
| Lateral error | RMS and max relative to the raceline |
| Compute | P50, P95, max of the controller cycle time |
| Saturation | % of time δ or δ̇ is at the limit |
| Sliding | max β, % of time with |β| > threshold |
| Robustness | rate of completed laps under perturbation (simulation) |
| Smoothness | energy of δ̇ (proxy for wear and stability) |

- Results recorded in a single table, with the model hash and each controller's version.

---

## 10. Schedule aligned with the test plan

| Phase | Tests done | Model available | MAP | MPC | MPPI | Simulator |
|---|---|---|---|---|---|---|
| **0** | — | `kinematic` with estimated values | kinematic table (= Pure Pursuit) | kinematic LTV-MPC | `kinematic` | `kinematic` |
| **1** | T00–T07 | identified `kinematic` | same, calibrated | same, calibrated | same, calibrated | same |
| **2** | T08–T12 | + `actuated`, delay | delay compensation | δ̇/a inputs, delay | δ̇/a sampling, delay | actuators + delay |
| **3** | T13 | `dynamic` (tires from T13) | **dynamic table** | NMPC (trials) | `dynamic` (trials) | `dynamic` |
| **4** | T14–T15 | validated `dynamic` | validated table | NMPC racing | `dynamic` racing | validated against the real car |
| **5** | T16 ready | + quick re-identification | regeneration at competition | runtime parameters | pytree | — |

From **phase 0**, the three teams can develop in parallel on the same base: moving from one phase to the next only means changing the model level and the parameter file, not the interfaces.

---

## 11. Integration into Arcus (surveyed December 2, 2026)

Compared against `arcus` (branch `global_localization`) and `arcus-simulation` (branch `improve_map_cleaner`). `arcus-vesc` was not reviewed.

### 11.1 Gaps with this architecture

| # | Finding in the code | Gap | Action |
|---|---|---|---|
| 1 | `pure_pursuit_params.yaml` contains `wheelbase_m: 0.325`, `a_lat_max`, `a_accel_max`, `a_brake_max` | Vehicle parameters in a controller's configuration (principle 5) | Move them to `arcus_vehicle_model/params`; Pure Pursuit reads them from there. |
| 2 | The simulator uses the `f1tenth_gym` defaults (`gym.make` without `params`), with l_f + l_r = 0.330 m | **Two different wheelbases** in the same stack (0.325 vs 0.330 m), neither measured | The `gym_bridge.py` bridge loads `active.yaml` and passes it as `params=`; T01 settles the value. |
| 3 | Pure Pursuit computes the speed profile itself (`calculateSpeed()`: finite-difference curvature, then forward/backward passes) | The profile is internal to one controller: MPC and MPPI could not reuse it | Move this computation to `gen_speed_profile.py`; Pure Pursuit reads the `vx_mps` column (§11.2). |
| 4 | `waypoints.csv` only contains `x, y`; yet `generate_raceline.py` computes `w_left`, `w_right` (`compute_track_widths`) without exporting them | Missing heading, curvature, speed, widths and μ that MPC and MPPI need | Extend the export to the §5.2 format. |
| 5 | Speed limits by zone: polygons in `speed_zones.csv`, applied by `track_zone_manager` → `arcus_master` | A second speed mechanism, parallel to the profile | Keep it as a **safety cap** applied by the master to all controllers; do not use it to tune performance. |
| 6 | No single state message: nodes read `/pf/pose/odom` (Pure Pursuit) or `/odometry/filtered` (`safety_node`) | Each controller would rebuild its state differently | A `state_estimator` node publishing `VehicleState` (§11.5). |
| 7 | `fake_imu` builds the simulated IMU **from `/cmd_vel`** | The simulated IMU reflects the command, not the simulated motion (no sliding, no delay) | Compute it from the simulator state. |
| 8 | Simulator: fixed steering delay of 2 steps (20 ms), actuators through the gym's internal `pid` | Different from the actuator model in §4.6 | Replace with `actuators.py` and `delay.py` (§11.3). |
| 9 | No identification data in `resources/` (no `/drive`, IMU or VESC) | — | See the test plan, §1.3. |

### 11.2 Raceline: migrating without breaking Pure Pursuit

1. `generate_raceline.py` exports the full format (§5.2), alongside the old `waypoints.csv` during the transition.
2. Pure Pursuit: if the file has a `vx_mps` column, use it; otherwise keep the current `calculateSpeed()`. Once all files are migrated, remove `calculateSpeed()`.
3. `gen_speed_profile.py` takes over the `calculateSpeed()` algorithm (same result for the same parameters, to be checked by a test), then moves on to the a_max(v)/a_min(v) envelopes and μ(s).

### 11.3 Simulator (`arcus-simulation`)

- `f1tenth_gym/gym/f110_gym/envs/dynamic_models.py`: replace `vehicle_dynamics_st` with a call to the `arcus_vehicle_model` NumPy backend (same call signature on the `base_classes.py` side, which calls it at the 4 RK4 stages).
- `base_classes.py`: replace `steer_buffer` and the `pid()` call with `actuators.py` + `delay.py`.
- `gym_bridge.py`: load `active.yaml` and pass `params=` to `gym.make`.
- `fake_imu`: publish r and a_y from the simulated state, with configurable noise and bias.
- The 0.01 s RK4 simulation step is fine; check that it stays stable with Pacejka (otherwise, substeps).

### 11.4 Arbitration by `arcus_master`

- Add the `map`, `mpc`, `mppi` and `sysid` sources: `/<name>/drive` topics, priorities in `master_node.yaml`, matching values in `arcus_msgs/msg/ErrorCode.msg` (`source`).
- `track_zone_manager` (`forced_algo`) and `algos.csv`: extend to the new controllers, which allows choosing the controller **per track zone**.
- The master cuts off a source that sends no heartbeat for more than `node_online_timeout_ms: 70`. For MPPI in Python/JAX: do the JIT compilation and a warm-up pass **before** publishing `OK`, and send the heartbeat from a thread separate from the control loop.
- Add the hash consistency check (§5.3) to the master.

### 11.5 State estimator

- Existing inputs: particle filter pose (`/pf/pose/odom`), v_x and r from the EKF (`/odometry/filtered`, which fuses VESC odometry and IMU).
- New `state_estimator` node → `VehicleState`: particle filter pose, v_x and r from the EKF, δ from the servo model applied to the last command, `vy_valid = false` initially.
- Later: estimate v_y (Kalman filter on the dynamic model, or derivative of the pose projected into the car frame).

### 11.6 Controller languages

| Controller | Proposal | Reason |
|---|---|---|
| **MAP** | Extension of `pure_pursuit` (C++): an option replaces `atan(2·L·sin α / L_d)` with the δ(a_lat, v) table | Reuses the existing lookahead point search, risk computation and recovery mode |
| **MPC** | New C++ node calling the C code generated by acados (generated in Python at build time) | Predictable latency, same style as the rest of the stack |
| **MPPI** | New Python node with JAX | JAX has no C++ API; it is also UPenn's choice |

### 11.7 Open questions

- **Onboard computer**: is there a GPU (Jetson)? Without a GPU, MPPI with 8192 samples is not realistic; K would have to be cut drastically or the implementation moved to C++ on CPU.
- **VESC configuration** (`arcus-vesc`): current ERPM and servo gain values, and the exact names of the VESC and IMU topics.
- **Branches**: both repositories are on working branches with uncommitted changes; decide where `arcus_vehicle_model` should start from.
