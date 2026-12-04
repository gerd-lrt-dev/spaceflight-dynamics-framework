# VER-FRM-006 — LVLH Construction and Projection

## Objective

Verify the SDF local vertical/local horizontal convention, deterministic singular-case fallbacks, and local position/velocity mapping.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
\mathbf h=\mathbf r\times\mathbf v,\quad
\mathbf d=-\frac{\mathbf r}{\|\mathbf r\|},\quad
\mathbf b=-\frac{\mathbf h}{\|\mathbf h\|},\quad
\mathbf f=\mathbf b\times\mathbf d.
\]
The SDF basis is forward, right, down; here b denotes right. For a nominal state,
\[
B=[\mathbf f\ \mathbf b\ \mathbf d],\qquad
\mathbf f\times\mathbf b=\mathbf d.
\]
For radial trajectories the orbital normal is undefined. The tested fallback constructs right from a reference axis crossed with down and normalizes it; the default reference is +Z, switched to +X in the tested pole-aligned case.
\[
\mathbf r_I=\mathbf r_o+B\mathbf r_L,\qquad
\mathbf v_I=\mathbf v_o+B\mathbf v_L.
\]
Inverse mapping subtracts the origin and uses the transpose of B.

# Common Reference Configuration

CoordinateTransformer; inertial origin equals the supplied reference state. Position in m, velocity in m/s. Basis component, unit norm, pairwise dot-product and cross-product tolerance 1e-12; state mapping tolerance 1e-9 per component. Test states are geometric reference inputs and need not represent dynamically attainable lunar orbits.

# Test Case 1 — Position Positive XVelocity Positive Y

GoogleTest name:

```text
VER_FRM_006_LVLH.PositionPositiveXVelocityPositiveY
```

## Fixed verification dataset and pass/fail rule

r=(1000,0,0), v=(0,100,0). F=(0,1,0), Right=(0,0,-1), Down=(-1,0,0). Origin position and velocity equal input. PASS: basis/origin checks within 1e-12; unit lengths, orthogonality and handedness.

# Test Case 2 — Position Positive YVelocity Negative X

GoogleTest name:

```text
VER_FRM_006_LVLH.PositionPositiveYVelocityNegativeX
```

## Fixed verification dataset and pass/fail rule

r=(0,1500,0), v=(-80,0,0). F=(-1,0,0), Right=(0,0,-1), Down=(0,-1,0). PASS: basis and orthonormality/handedness within 1e-12.

# Test Case 3 — Arbitrary Non Collinear State

GoogleTest name:

```text
VER_FRM_006_LVLH.ArbitraryNonCollinearState
```

## Fixed verification dataset and pass/fail rule

r=(2,3,4), v=(-1,5,2). Frozen basis:

```text
Down    = (-0.3713906763541037, -0.5570860145311556,
           -0.7427813527082074)
Right   = ( 0.6759263694193746,  0.3862436396682141,
           -0.6276459144608478)
Forward = (-0.6365473341714539,  0.7351673436909748,
           -0.2331018406825042)
```

PASS: component references and orthonormality/handedness within 1e-12.

# Test Case 4 — Degenerate Radial Trajectory Fallback

GoogleTest name:

```text
VER_FRM_006_LVLH.DegenerateRadialTrajectoryFallback
```

## Fixed verification dataset and pass/fail rule

r=(1000,0,0), v=(25,0,0). Cross product vanishes. +Z reference gives Down=(-1,0,0), Right=(0,-1,0), Forward=(0,0,-1). PASS: component and orthonormality/handedness bounds 1e-12.

# Test Case 5 — Degenerate Pole Aligned Fallback

GoogleTest name:

```text
VER_FRM_006_LVLH.DegeneratePoleAlignedFallback
```

## Fixed verification dataset and pass/fail rule

r=(0,0,1000), v=(0,0,-10). +X fallback reference gives Down=(0,0,-1), Right=(0,1,0), Forward=(-1,0,0). PASS: component and orthonormality/handedness bounds 1e-12.

# Test Case 6 — LVLHto MCIKnown Local Offset

GoogleTest name:

```text
VER_FRM_006_Projection.LVLHtoMCIKnownLocalOffset
```

## Fixed verification dataset and pass/fail rule

Reference origin r=(1000,0,0), v=(0,100,0), basis as TC1. Local r=(10,20,30), v=(1,2,3); expected MCI r=(970,10,-20), v=(-3,101,-2). PASS: state component errors <=1e-9.

# Test Case 7 — MCIto LVLHKnown Offset

GoogleTest name:

```text
VER_FRM_006_Projection.MCItoLVLHKnownOffset
```

## Fixed verification dataset and pass/fail rule

Same origin as TC6; MCI r=(970,10,-20), v=(-3,101,-2). Expected local r=(10,20,30), v=(1,2,3). PASS: state component errors <=1e-9.

# Test Case 8 — LVLHto MCIto LVLH

GoogleTest name:

```text
VER_FRM_006_Roundtrip.LVLHtoMCItoLVLH
```

## Fixed verification dataset and pass/fail rule

Origin r=(2500,-1200,700), v=(15,30,-8); local r=(125,-40,60), v=(-2,5,3). Transform to MCI and back. PASS: recover original within 1e-9 per component.

# Verification Summary

All 8 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-006_LVLH.cpp](VER-FRM-006_LVLH.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_006
```

# Scope of Evidence

Local geometric basis and offset projection only; radial fallback is a deterministic coordinate convention, not an orbital plane. No LVLH relative-motion differential equations or rotating-basis derivative terms are tested.
