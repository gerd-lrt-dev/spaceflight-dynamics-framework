# VER-FRM-001 — Landing-Site Frame and Free-Fall Pipeline

## Objective

Verify the integrated backend pipeline from mission JSON through authoritative MCI state, one deterministic lunar free-fall step and derived telemetry.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Analytical references and frozen values are distinguished from measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (`EXPECT_NEAR`). A roundtrip is consistency evidence, not an independent physical oracle. No new acceptance criteria are imposed on the existing implementation.

# Mathematical Reference

\[
\mathbf v_I=R_z(\theta)(\mathbf v_F+\boldsymbol\omega_M\times\mathbf r_F),
\quad \theta=\omega_M t.
\]
\[
\mathbf a_0=-\mu_M\frac{\mathbf r_0}{\|\mathbf r_0\|^3},\quad
\mathbf r_1=\mathbf r_0+\mathbf v_0\Delta t+\tfrac12\mathbf a_0\Delta t^2,\quad
\mathbf v_1=\mathbf v_0+\mathbf a_0\Delta t.
\]
The position update uses pre-step velocity; the reference is a one-step constant-acceleration update, not an exact continuous orbital solution.

# Common Reference Configuration

JSON: emptyMass 1500 kg; fuelM 0; CoM zero; inertia diag(850,910,720); initial position and velocity frames ENU; ENU position (0,0,300) m, velocity (0,0,-20) m/s; identity attitude; initial SBF CoM zero; MSC landing site (0,0,0); structuralIntegrity 0.25, safeVelocity 5.0; no tanks or engines. R = 1737400 m, omegaMoon = 2.6617e-6 rad/s. dt = 0.1 s. Component tolerances: position 1e-6 m, velocity 1e-9 m/s, basis and angular 1e-12, lateral ENU 1e-4 (m or m/s).

# Test Case 1 — Configuration Parsing

GoogleTest name:

```text
VER_FRM_001_LandingPipeline.ConfigurationParsing
```

## Purpose and procedure

Parse reference JSON using parseLander and parseMissionContext.

## Fixed verification dataset and pass/fail rule

**Reference:** ENU enum, specified ENU position and velocity, MSC latitude/longitude/altitude zero.

**PASS:** Exact enum; position/velocity/angular tolerances.

# Test Case 2 — Initialization To Authoritative MCIState

GoogleTest name:

```text
VER_FRM_001_LandingPipeline.InitializationToAuthoritativeMCIState
```

## Purpose and procedure

Construct spacecraft; inspect getFullSimulationData at t=0.

## Fixed verification dataset and pass/fail rule

**Reference:** Landing site and ENU origin (1737400,0,0); E=(0,1,0), N=(0,0,1), U=(1,0,0); MCI position (1737700,0,0); velocity (-20,4.62523609,0); MCI FrameContext equals StateVector; ENU matches original inputs.

**PASS:** Position, velocity and basis tolerances.

# Test Case 3 — One Step Free Fall Matches Analytical Reference

GoogleTest name:

```text
VER_FRM_001_LandingPipeline.OneStepFreeFallMatchesAnalyticalReference
```

## Purpose and procedure

Construct fresh spacecraft; updateStep(0.1). Reference ax=-1.6344355093979974 m/s².

## Fixed verification dataset and pass/fail rule

**Reference:** MCI r=(1737697.9918278225,0.462523609,0); v=(-20.1634435509398,4.62523609,0). FrameContext matches StateVector.

**PASS:** Position and velocity tolerances; radial X position <1737700 and X velocity <-20.

# Test Case 4 — Post Step Landing Site Relative State Remains Physical

GoogleTest name:

```text
VER_FRM_001_LandingPipeline.PostStepLandingSiteRelativeStateRemainsPhysical
```

## Purpose and procedure

Construct fresh spacecraft; update one step; inspect ENU state.

## Fixed verification dataset and pass/fail rule

**Reference:** East and North position and velocity near zero; Up position decreases from 300 and Up velocity below -20.

**PASS:** Lateral absolute tolerance 1e-4; strict Up inequalities.

# Test Case 5 — Backend Telemetry Snapshot Is Internally Consistent

GoogleTest name:

```text
VER_FRM_001_LandingPipeline.BackendTelemetrySnapshotIsInternallyConsistent
```

## Purpose and procedure

Construct fresh spacecraft; update one step; query backend snapshot.

## Fixed verification dataset and pass/fail rule

**Reference:** Time 0.1; MCI state consistency; MSC site zero; MCMF site (R,0,0); MCI, MCMF, ENU and LVLH position and velocity finite.

**PASS:** Time tolerance 1e-12 s, position/velocity/angular tolerances; all listed finite checks true.

# Verification Summary

All 5 registered GoogleTest cases in this package must satisfy the stated assertions.

# Execution Evidence

- Source: [VER-FRM-001_LandingPipeline.cpp](VER-FRM-001_LandingPipeline.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- The maintainer reported 72/72 tests passing in the complete local CTest run following VER-ROT-002 implementation. No individual residuals or raw execution log were supplied for this reconstruction; the values above are reference data, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_001
```

# Scope of Evidence

Backend snapshot only; frontend TelemetryMapper and XML serialization are not linked by this verification. No long-duration landing or orbital trajectory validation.
