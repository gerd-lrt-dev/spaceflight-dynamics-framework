# VER-MASS-001 — Fuel Consumption and Mass Propagation

| Attribute | Value |
|---|---|
| Task | T09 / [#73](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/issues/73) |
| Verification type | Analytical / integration verification |
| Status | Draft — pending technical review |
| Related verification | VER-MASS-001A (T20 / #89) |
| Target directory | `tests/verification/VER-MASS/` |

## 1. Objective

Verify the consistency of the production propulsion, fuel reservoir, spacecraft mass and translational dynamics models under deterministic operating conditions. Expected values shall be derived independently of production code.

## 2. Mathematical reference

For an ideal engine with constant specific impulse, the positive propellant consumption rate is

$$q_i = \frac{\|\mathbf F_i\|}{I_{sp,i}g_0}, \qquad g_0=9.80665\;\mathrm{m/s^2}.$$

This relation is a proposed reference and must be confirmed against the production engine law before implementation. If SDF uses an equivalent exhaust velocity or a different flow law, document that law and revise the numerical reference accordingly.

For engines drawing from a common reservoir, while sufficient fuel is available:

$$q=\sum_i q_i,\qquad m_f(t)=m_{f,0}-qt,\qquad m(t)=m_d+m_f(t).$$

For a fixed step with depletion clamping:

$$\Delta m_{f,k}=\min(m_{f,k},q\Delta t),\qquad m_{f,k+1}=m_{f,k}-\Delta m_{f,k}.$$

With all other forces disabled, the instantaneous translational acceleration is

$$\mathbf a(t)=\frac{\sum_i\mathbf F_i(t)}{m(t)}.$$

The flow rates are summed as scalars; thrust forces are summed as vectors. Opposing thrust forces do not cancel propellant consumption.

## 3. Test configuration

| Parameter | Value | Unit |
|---|---:|---|
| Dry mass | 100 | kg |
| Initial fuel mass / tank capacity | 20 | kg |
| Initial total mass | 120 | kg |
| Specific impulse (each engine) | 100 | s |
| Engine A thrust magnitude | 98.0665 | N |
| Engine B thrust magnitude | 49.03325 | N |
| Time step | 0.1 | s |
| Nominal duration | 10 | s |
| Number of steps | 100 | — |

Use a fixed attitude, aligned thrust along the positive x-axis of the evaluation frame, no gravity or other external forces, and no torque. Reset the fixture before each case. Use the production engine, tank, mass-update and physics paths; do not replace the functionality under verification with mocks. The values above are proposed test inputs, not spacecraft design parameters.

## 4. Test cases

### TC01 — Constant engine operation

**Objective:** Verify the engine flow law and accumulated fuel and total mass.

Activate engine A for 100 steps. Independently derive $q_A=0.1$ kg/s and consumption per step of 0.01 kg.

| Time [s] | Consumed fuel [kg] | Remaining fuel [kg] | Total mass [kg] |
|---:|---:|---:|---:|
| 0 | 0 | 20 | 120 |
| 0.1 | 0.01 | 19.99 | 119.99 |
| 5 | 0.5 | 19.5 | 119.5 |
| 10 | 1 | 19 | 119 |

Verify the production flow rate, each step's consumption and mass, and the final cumulative consumption. Check mass consistency after each update.

### TC02 — Zero thrust

**Objective:** Verify that an inactive engine does not consume propellant.

Set all engines to zero thrust and propagate for 100 steps. Expected flow and consumption are zero; fuel mass remains 20 kg and total mass remains 120 kg at every step. With external forces disabled, acceleration is zero.

### TC03 — Multiple propulsion sources

**Objective:** Verify aggregation of individual engine consumption.

Activate engines A and B simultaneously for 100 steps using the production routing for a shared reservoir (or document equivalent separate tank allocation).

Expected individual flows: 0.1 and 0.05 kg/s. Total flow: 0.15 kg/s. Per-step consumption: 0.015 kg. Final consumed mass: 1.5 kg; remaining fuel: 18.5 kg; total mass: 118.5 kg.

If supported, repeat with engine B pointing opposite to A. The fuel results must remain unchanged, while net thrust changes from 147.09975 N to 49.03325 N. This distinguishes scalar flow aggregation from vector force aggregation.

### TC04 — Fuel depletion and dry mass boundary

**Objective:** Verify depletion clamping and consistency of the propulsion state at an empty reservoir.

Override initial fuel mass to 0.025 kg (capacity remains 20 kg). Activate engine A for five steps.

| Step | Requested consumption [kg] | Actual consumption [kg] | Remaining fuel [kg] | Total mass [kg] |
|---:|---:|---:|---:|---:|
| 0 | — | — | 0.025 | 100.025 |
| 1 | 0.01 | 0.01 | 0.015 | 100.015 |
| 2 | 0.01 | 0.01 | 0.005 | 100.005 |
| 3 | 0.01 | 0.005 | 0 | 100 |
| 4 | 0.01* | 0 | 0 | 100 |
| 5 | 0.01* | 0 | 0 | 100 |

*Nominal demand if the command remains active; actual engine demand may be zero after shutdown.

Assert non-negative fuel mass, total mass not below dry mass, cumulative actual consumption of 0.025 kg, and zero delivered thrust for subsequent fully depleted steps. The partial depletion step has fuel for only 0.05 s at nominal flow. Its delivered impulse should be 4.903325 N s if fractional-step burning is supported. Confirm the production depletion policy before making this an acceptance assertion; do not silently accept full-step thrust with insufficient fuel. Record any discrepancy as a model limitation or defect.

VER-MASS-001A provides complementary isolated tank checks (non-positive requests, fill ratio and empty state). It does not replace this integrated case.

### TC05 — Mass-dependent acceleration

**Objective:** Verify that the translational physics model uses the current spacecraft mass.

Repeat TC01 and evaluate the production acceleration at the following synchronized mass states, with engine A active:

| Time [s] | Mass [kg] | Expected x-acceleration [m/s²] |
|---:|---:|---:|
| 0 | 120 | 0.817220833333 |
| 5 | 119.5 | 0.820640167364 |
| 10 | 119 | 0.824088235294 |

Use the analytical expression $a_x=98.0665/m(t)$ rather than rounded table values in assertions. Transverse acceleration must be zero. Verify increasing acceleration as mass decreases. Establish whether the integrator samples mass before or after the step and compare against the corresponding analytical state; do not compare quantities from different timestamps. This case verifies instantaneous acceleration, not trajectory integration accuracy.

## 5. Numerical tolerances

Proposed absolute tolerances for double-precision deterministic tests:

| Quantity | Tolerance |
|---|---:|
| Mass flow | 1e-10 kg/s |
| Fuel / total mass / cumulative consumption | 1e-9 kg |
| Force | 1e-9 N |
| Acceleration component | 1e-9 m/s² |

These tolerances allow floating-point accumulation over 100 steps without masking a missing mass update or an incorrect flow law. Confirm production precision and justify any adjustment. Check finite values explicitly. Physical bounds are separate invariants and must not be hidden by approximate equality.

## 6. Automated verification and acceptance criteria

- Implement under `tests/verification/VER-MASS/` using GoogleTest and production components.
- Register with CTest; no Qt dependency.
- Use diagnostic assertions identifying the case, step and quantity.
- All five cases must pass with the agreed reference law and depletion policy.
- Record the actual test execution, configuration, tolerances and results in the verification evidence; publish a summary on the SDF website.
- No unrelated production changes; document reproducible defects separately.
- Contribute evidence to issue #48.

## 7. Review items

- Confirm the implemented engine mass-flow law and constants.
- Confirm production tank routing and mass-update / acceleration evaluation order.
- Agree the fractional-step depletion policy and numerical tolerances.
- Align final heading structure and filename with the existing T08 Markdown specification.

No verification execution or pass status is claimed by this specification.

## 8. Implementation review — executable reference adaptation

The original tables above describe an ideal constant-thrust reference using
standard gravity 9.80665 m/s². They are retained for traceability, but are
**not the executable reference** for the current production configuration.

The production main engine uses 9.81 m/s² and starts with zero actual thrust.
A zero time constant is not supported (EngineConfig accepts 0.05–3 s).
The tests retain the specified target thrusts, Isp, initial masses, step and
duration and use the minimum valid time constant of 0.05 s. No preconditioning
fuel is consumed or silently reset. For step k, independently calculate:

- F_k = F_target (1 - exp(-k dt / tau))
- q_k = F_k / (Isp * 9.81)
- C_n = F_target dt / (Isp * 9.81) [n - r(1-r^n)/(1-r)], r = exp(-dt/tau)
- m_f,n = m_f,0 - C_n (before depletion)

For multiple main engines, the percentage command operates both at their
configured maximum target; both draw from tank ID 0. Individual flow is
checked directly on production engine instances, and aggregate flow, fuel
mass and signed vector force are checked through spacecraft. TC03 has two
registered tests for this reason.

The spacecraft constructor does not expose a gravity-off configuration.
TC02 and TC05 therefore isolate the thrust contribution by subtracting the
independently evaluated central gravity at the pre-step position from the
observed velocity increment divided by dt. The reference gravitational
parameter is 1.635 * 1737400² m³/s², matching the documented production
environment convention. The initial MCI state is (1837400,0,0) m and
(0,100,0) m/s; attitude is identity and engine positions are zero.

TC05 uses the analytical **pre-step** mass for acceleration because
updateStep samples mass before updating propulsion. Post-step total mass
is checked separately against dry mass plus actual remaining fuel. The
initial state mass must also be consistent. The nominal constant-thrust
acceleration table is not used as a transient reference.

TC04 uses the same transient law and clamps the independent expected
consumption at remaining fuel. The impulse budget assertion requires
step-average delivered force times dt not to exceed available propellant
times Isp * 9.81. This does not select an internal fractional-burn algorithm.
Fully depleted subsequent steps require zero thrust and zero flow.
The partial-step policy remains subject to maintainer review; failure is
not waived.

### Static review findings (not test execution results)

- spacecraft::setDefaultValues initializes a separate totalMass member
  rather than StateVector::totalMass; getTotalMass reads the latter.
- spacecraft::updateStep updates StateVector::totalMass before propulsion,
  leaving the post-step mass potentially one consumption step behind.
- Thrust::updatePropulsion returns when all tanks are empty without clearing
  previous thrust/flow; it also clamps fuel without scaling partial-step
  thrust. TC04 intentionally exposes these discrepancies.

No production fixes, tolerance relaxation or PASS claims are included.
The original absolute tolerances are retained. The reference adaptations and
depletion criterion require technical review before final acceptance.

### Reproduction

```bash
cmake -S . -B build-tests -DBUILD_FRONTEND=OFF
cmake --build build-tests --parallel
ctest --test-dir build-tests --output-on-failure -R VER_MASS_001
```

Six integrated/reference tests and three isolated T20 tank tests are registered
through the existing verification target. Execution remains pending.

### Central gravity convention — B15 (#95)

The main-engine mass-flow call currently duplicates the Earth gravity literal,
whereas the RCS model reads EnvironmentConfig::earthGravity. B15 tracks the
production correction. The acceptance reference retains the independently
specified value 9.81 m/s², and an additional GoogleTest explicitly checks the
central configuration against that value. Deriving all expected values directly
from the production constant would conceal an unintended change to the physical
baseline. After B15, both engine models must use the centralized constant;
no change to its numerical value is proposed. A passing numerical test alone
cannot distinguish a hard-coded identical literal from the configuration member;
the B15 implementation also requires source review.

The additional configuration test brings the total VER-MASS test count to ten
(seven parent/reference tests and three T20 tank tests). Build and execution
remain pending.
