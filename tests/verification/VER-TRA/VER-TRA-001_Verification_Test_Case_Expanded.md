# VER-TRA-001 — Free Translational Motion

## Objective

Verify the production translational integration path for uniform rectilinear motion with zero acceleration. Gravity and thrust physics are intentionally excluded.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Analytical references and frozen values are distinguished from measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (`EXPECT_NEAR`). A roundtrip is consistency evidence, not an independent physical oracle. No new acceptance criteria are imposed on the existing implementation.

# Mathematical Reference

\[
\mathbf a=0,\qquad \mathbf v(t)=\mathbf v_0,\qquad
\mathbf r(t)=\mathbf r_0+t\mathbf v_0.
\]

# Common Reference Configuration

Inertial Cartesian coordinates; mass 1000 kg; zero thrust; ZeroAccelerationModel, DummyRotationalModel and DummySensor; production physics facade and EulerIntegrator.

# Test Case 1 — Matches Analytical Solution

GoogleTest name:

```text
VER_TRA_001_FreeTranslation.MatchesAnalyticalSolution
```

## Purpose and procedure

Initial position (1000, -2000, 3000) m; velocity (10, -5, 2) m/s; dt = 0.1 s; 100 steps. At each step compute acceleration, update position from pre-step velocity and then update velocity.

## Fixed verification dataset and pass/fail rule

**Reference:** Final position (1100, -2050, 3020) m; velocity (10, -5, 2) m/s.

**PASS:** Each position component within 1e-9 m; each velocity component within 1e-12 m/s.

# Verification Summary

All 1 registered GoogleTest case in this package must satisfy the stated assertions.

# Execution Evidence

- Source: [VER_TRA_001_FreeTranslation.cpp](VER_TRA_001_FreeTranslation.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- The maintainer reported 72/72 tests passing in the complete local CTest run following VER-ROT-002 implementation. No individual residuals or raw execution log were supplied for this reconstruction; the values above are reference data, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_TRA_001
```

# Scope of Evidence

Single zero-acceleration trajectory. No independent gravity, force, frame transformation or nonzero-acceleration convergence evidence.
