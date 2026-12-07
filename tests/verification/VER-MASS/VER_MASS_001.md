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