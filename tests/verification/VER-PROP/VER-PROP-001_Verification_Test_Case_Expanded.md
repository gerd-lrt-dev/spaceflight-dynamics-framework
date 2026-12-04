# VER-PROP-001 — Propulsion Force and Torque Generation

## Objective

Verify main-engine and RCS thrust buildup, body-frame force and torque generation, aggregation and translation-axis signs independently of downstream dynamics.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Analytical references and frozen values are distinguished from measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (`EXPECT_NEAR`). A roundtrip is consistency evidence, not an independent physical oracle. No new acceptance criteria are imposed on the existing implementation.

# Mathematical Reference

\[
T(t)=T_\mathrm{target}(1-e^{-t/\tau}),\quad
\mathbf F_i=T_i\hat{\mathbf d}_i,\quad
\boldsymbol\tau_i=\mathbf r_i\times\mathbf F_i.
\]
\[
\mathbf F_\mathrm{total}=\sum_i\mathbf F_i,\qquad
\boldsymbol\tau_\mathrm{total}=\sum_i\boldsymbol\tau_i.
\]
For a single RCS thruster after one step,
\[
A=40(1-e^{-1})\approx25.2848223531\;\mathrm N.
\]

# Common Reference Configuration

SBF; each case uses fresh Thrust instance and tank ID 0, capacity and initial mass 100 kg. dt = 0.05 s. Main engine Isp 300 s, tau 0.5 s, configured ramp parameter 8.0, target 1000 N, direction -Z, position zero. RCS Isp 285 s, max 40 N, tauOn = tauOff = 0.05 s, command delay and minimum pulse width zero. Translation commands use the requested axis vector with scalar argument 0.0; rotation command (0,0,-1), zero secondary vector. Force tolerance 1e-8 N, torque tolerance 1e-8 N m, zero-reference tolerance 1e-10 in corresponding units.

# Test Case 1 — Main Engine Matches Analytical Magnitude Direction And Zero Torque

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.MainEngineMatchesAnalyticalMagnitudeDirectionAndZeroTorque
```

## Purpose and procedure

Set target 1000 N; propagate 50 steps, sample steps 10 and 50.

## Fixed verification dataset and pass/fail rule

**Reference:** T(0.5 s) = 632.1205588 N; T(2.5 s) = 993.2620530 N (display rounded); final F=(0,0,-T); torque zero.

**PASS:** Magnitudes and force components within 1e-8 N of unrounded expression; torque components within 1e-10 N m.

# Test Case 2 — Single Off Center RCSMatches Analytical Force And Torque

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.SingleOffCenterRCSMatchesAnalyticalForceAndTorque
```

## Purpose and procedure

One +X translation thruster at (0,1,0) m; command +X, update once.

## Fixed verification dataset and pass/fail rule

**Reference:** F=(A,0,0) N; torque=(0,0,-A) N m.

**PASS:** Force 1e-8 N; torque 1e-8 N m per component.

# Test Case 3 — Symmetric RCSPair Produces Pure Translation

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.SymmetricRCSPairProducesPureTranslation
```

## Purpose and procedure

Two +X translation thrusters at (0,+1,0) and (0,-1,0) m; command +X; update once.

## Fixed verification dataset and pass/fail rule

**Reference:** F=(2A,0,0); torque zero.

**PASS:** Force 1e-8 N; zero torque 1e-10 N m.

# Test Case 4 — Opposed RCSPair Produces Pure Torque

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.OpposedRCSPairProducesPureTorque
```

## Purpose and procedure

Rotation thrusters +X at (0,1,0), -X at (0,-1,0), both assigned -Z rotation; update once.

## Fixed verification dataset and pass/fail rule

**Reference:** Net force zero; torque=(0,0,-2A).

**PASS:** Zero force 1e-10 N; torque 1e-8 N m.

# Test Case 5 — Combined RCSCommands Produce Expected Force And Torque

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.CombinedRCSCommandsProduceExpectedForceAndTorque
```

## Purpose and procedure

Combine the two translation and two rotation thrusters from TC3/TC4; issue both commands, update once.

## Fixed verification dataset and pass/fail rule

**Reference:** All-engine force=(2A,0,0); torque=(0,0,-2A).

**PASS:** Force 1e-8 N; torque 1e-8 N m.

# Test Case 6 — Translation Axis Sweep Matches Body Axis Sign Convention

GoogleTest name:

```text
VER_PROP_001_PropulsionGeneration.TranslationAxisSweepMatchesBodyAxisSignConvention
```

## Purpose and procedure

For each of +X,-X,+Y,-Y,+Z,-Z, create one translation thruster at zero lever arm and command its matching unit direction d. Update once.

## Fixed verification dataset and pass/fail rule

**Reference:** F=A d; torque zero for all six directions.

**PASS:** Force 1e-8 N; zero torque 1e-10 N m per component in every sweep iteration.

# Verification Summary

All 6 registered GoogleTest cases in this package must satisfy the stated assertions.

# Execution Evidence

- Source: [VER-PROP-001_PropulsionGeneration.cpp](VER-PROP-001_PropulsionGeneration.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- The maintainer reported 72/72 tests passing in the complete local CTest run following VER-ROT-002 implementation. No individual residuals or raw execution log were supplied for this reconstruction; the values above are reference data, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_PROP_001
```

# Scope of Evidence

Isolated propulsion generation and selected allocation commands; no fuel-depletion, actuator-delay, attitude/translation propagation or SBF-to-MCI verification.
