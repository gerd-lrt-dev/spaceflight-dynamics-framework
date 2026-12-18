# VER-SEN-001 — G-Load and Sensor Mathematics

| Attribute | Value |
|---|---|
| Task | T11 / [#75](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/issues/75) |
| Verification type | Analytical sensor verification and integration checks |
| Status | Draft — pending technical review and execution |
| Baseline | SDF Light v0.1 |
| Related work | [T22 / VER-SEN-001A](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/issues/91), sensor evidence for #48 |
| Proposed test file | `tests/verification/VER-SEN/VER_SEN_001_GLoad.cpp` |

## 1. Objective

Verify the scalar load reported by the production sensor and check that the spacecraft supplies the same gravitational acceleration used by the translational dynamics. Separate the sensor arithmetic, the interface contract and the spacecraft data path so that a failure can be localized.

**Review decision required for TC05.** The proposed acceptance reference includes surface support in the accelerometer reading. The current landed branch removes that contribution. TC07 independently checks the gravity vector in flight. Predictions below come from source inspection. No test has been executed.

## 2. Mathematical reference

Use simultaneous vectors in the same Moon-centered inertial (MCI) basis. All acceleration components are in m/s². Let $\mathbf a$ be the total kinematic acceleration including gravity, $\mathbf g$ the signed local gravitational acceleration, and $\mathbf f$ the specific force at the center of mass. The scalar output $G$ is dimensionless, conventionally expressed in Earth g.

$$
\mathbf f=\mathbf a-\mathbf g,\qquad
G=\frac{\sqrt{f_x^2+f_y^2+f_z^2}}{g_0},\qquad
g_0=9.80665\;\mathrm{m/s^2}.
$$

Use independent reference constants $g_0$ and $g_L=1.635\;\mathrm{m/s^2}$ for this baseline. Check the configured values explicitly. Use $\mathbf b=(0,0,-g_L)$ as a synthetic local field in TC01–TC06. It is valid at the positive MCI z-axis on the model surface. It is not a global lunar gravity vector.

A common orthogonal rotation of both input vectors preserves the norm. Reversing the specific force preserves the magnitude. Reversing only the total acceleration generally changes the result. No signed body-axis reading, noise, bias, filtering or sensor offset is modeled here.

### Static support and the landed flag

At rest, gravity and support balance, so $\mathbf a=0$ and $\mathbf f=-\mathbf g$. The [physics interface](../../../backend/include/physics.h) describes this nonzero load. The [sensor implementation](../../../backend/src/Sensory_Perception/sensorModel.cpp) currently subtracts a second term $\mathbf r=-\mathbf g$ when landed.

$$
G_{\mathrm{landed,code}}=\frac{\|\mathbf a-\mathbf g-\mathbf r\|}{g_0}
=\frac{\|\mathbf a\|}{g_0}.
$$

For static lunar contact this yields zero. The proposed reference is $g_L/g_0=0.166723600822$. If the intended product is instead a support-excluded load, document that distinct quantity in the interface and revise TC05 before implementation. Do not accept both results for the same contract.

## 3. Common setup and criteria

- Construct the production `SensorModel` with a live `EnvironmentConfig`. Use double precision and the public `computeGLoad(a, g, isLanded)` interface.
- Supply literal vectors and derive expected scalars independently. Do not use the production norm, gravity routine or another sensor output as the analytical oracle.
- Require a finite, nonnegative scalar on every call. Use absolute tolerance $10^{-12}$ in Earth g, including zero. The inputs are of order tens of m/s² or less. This allows double-precision subtraction and normalization error while resolving the model discrepancies below.
- Record case ID, execution layer, landed flag, input vectors, expected and actual G, and absolute residual. For spacecraft runs include the pre-step MCI position, state and net thrust.
- Keep the existing [T22 scaffold](VER_SEN_001A_GLoadReference.cpp) independent. Reuse reviewed contributor evidence where the inputs and criteria coincide. Do not count unimplemented cases as passes.

## 4. Test cases

### TC01 — Free fall and zero field

Run airborne with $\mathbf a=\mathbf g$ for each of $(0,0,0)$, $\mathbf b$ and $(1,-2,3)$. Require $G=0$ in every case. The oblique field detects a hidden vertical-axis assumption.

### TC02 — Reference acceleration and normalization

Use the following airborne inputs. The first pair separates reference normalization from gravity subtraction. The third row checks that local gravity does not replace Earth gravity in the denominator.

| Total acceleration | Gravity | Expected G |
|---|---|---:|
| $(9.80665,0,0)$ | zero | 1 |
| $(0,0,8.17165)$ | $\mathbf b$ | 1 |
| $(0,0,0)$ | $\mathbf b$ | $1.635/9.80665$ |

### TC03 — Multi-axis magnitude and basis invariance

Use $\mathbf a=(3,-4,10.365)$ and $\mathbf g=\mathbf b$. The residual is $(3,-4,12)$ with magnitude $\sqrt{9+16+144}=13$. Repeat after the cyclic permutation $(x,y,z)\mapsto(z,x,y)$ with $\mathbf a'=(10.365,3,-4)$ and $\mathbf g'=(-1.635,0,0)$. Both calls are airborne and must return $13/9.80665$.

### TC04 — Direction reversal and signed gravity subtraction

Use $\mathbf g=\mathbf b$ and airborne mode throughout.

| Total acceleration | Specific force z component | Expected G |
|---|---:|---:|
| $(0,0,8.17165)$ | +9.80665 | 1 |
| $(0,0,-11.44165)$ | −9.80665 | 1 |
| $(0,0,-8.17165)$ | −6.53665 | $6.53665/9.80665$ |

The last row distinguishes reversing total acceleration from reversing specific force.

### TC05 — Static surface support

Hold $\mathbf a=0$ and $\mathbf g=\mathbf b$ fixed. Run the flag sequence false, true, false. The airborne stationary case represents supported hover. The landed case represents static surface contact. Both require the same specific-force magnitude under the proposed contract.

**Pass** when all three readings equal $g_L/g_0$ within tolerance and a landed zero-field control returns zero. The middle reading is predicted to fail on the current baseline. Record the discrepancy separately from TC01 free fall.

### TC06 — Production physics interface

Construct `physics` with the production sensor and normal production dependencies. Call `physics::computeGLoad` with the rotated TC03 inputs and the TC05 flag sequence. Evaluate each against its independent reference. Also compare with direct sensor results to distinguish propagation defects from sensor-model defects. Agreement between the two layers alone is insufficient.

### TC07 — Spacecraft free fall away from the reference axis

Use an operational spacecraft of finite positive mass, zero velocity, identity attitude, zero angular rate, engines off, no commands and zero net thrust. Initialize a fresh fixture per row. Confirm the pre-step position through the public MCI getter. Advance one `updateStep(0.01)` and read `getGload()`. Require operational state throughout.

Use $R=1\,737\,400$ m and $\mu=g_LR^2$. The [lunar model](../../../backend/src/Physics/basicMoonGravityModel.cpp) gives $\mathbf g(\mathbf r)=-\mu\mathbf r/\|\mathbf r\|^3$. With no thrust, $\mathbf a=\mathbf g(\mathbf r)$ at the same pre-step position.

| Initial MCI position | Independent gravity (m/s²) | Required G | Predicted G with fixed field |
|---|---|---:|---:|
| $(2R,0,0)$ | $(-0.40875,0,0)$ | 0 | 0.171854754118 |
| $(0,2R,0)$ | $(0,-0.40875,0)$ | 0 | 0.171854754118 |
| $(3R,0,0)$ | $(-1.635/9,0,0)$ | 0 | $g_L\sqrt{1+1/81}/g_0$ |

**Pass** only if all three readings are zero within tolerance. The diagnostic column follows from subtracting $\mathbf b$ instead of the local field. [spacecraft::updateGLoad](../../../backend/src/spacecraft.cpp) currently ignores its gravity argument and forwards the fixed configuration vector. Its caller also supplies that fixed vector. Correcting only the forwarding step would leave this discrepancy unresolved.

### TC08 — Deterministic repeatability

Run the direct cases twice on the same instance and once on a freshly constructed instance. Interleave free fall, multi-axis loading and landed contact. Repeat TC07 with fresh fixtures. Compare corresponding outputs bit for bit within one executable and floating-point environment. Require finite values before comparison. Report the first differing case and repetition. Deterministic but biased readings still fail their analytical cases.

## 5. Execution and evidence

Register the proposed source in the existing `verification_tests` target. Use suite `VER_SEN_001_GLoad` and descriptive TC01–TC08 names. Run headless.

```bash
cmake -S . -B build-tests -DBUILD_FRONTEND=OFF -DBUILD_TESTING=ON
cmake --build build-tests --target verification_tests
ctest --test-dir build-tests -R '^VER_SEN_001_GLoad\.' --output-on-failure
```

Record commit, compiler, configuration, per-case readings, maximum absolute residual and pass/fail. Confirm all eight cases were discovered. Preserve failing baseline evidence before any correction and rerun the full regression suite afterward. Review the [spacecraft header](../../../backend/include/spacecraft.h) annotations that currently label the normalized output in m/s².

Publish the accepted convention, measured results and remaining limitations in the website Verification section. Credit T11 toward #48 only after the contract is agreed and all required checks pass.
