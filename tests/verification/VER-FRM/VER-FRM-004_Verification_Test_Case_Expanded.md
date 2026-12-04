# VER-FRM-004 — MCI and MCMF Lunar Rotation

## Objective

Verify inertial-to-Moon-fixed transformations including the rotational velocity transport term and independent physical rotation sign.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
\theta=\omega_M t,\qquad
R_z(\theta)=\begin{bmatrix}\cos\theta&-\sin\theta&0\\\sin\theta&\cos\theta&0\\0&0&1\end{bmatrix}.
\]
\[
\mathbf r_F=R_z(-\theta)\mathbf r_I,\quad
\mathbf v_F=R_z(-\theta)(\mathbf v_I-\boldsymbol\omega_M\times\mathbf r_I),
\]
\[
\mathbf r_I=R_z(\theta)\mathbf r_F,\quad
\mathbf v_I=R_z(\theta)(\mathbf v_F+\boldsymbol\omega_M\times\mathbf r_F).
\]
Positive lunar rotation about +Z carries a fixed +X point toward inertial +Y.

# Common Reference Configuration

R = 1737400 m, omegaMoon = 2.6617e-6 rad/s, frames aligned at t=0. Position tolerance 1e-6 m; velocity tolerance 1e-9 m/s, both componentwise. Epochs are seconds.

# Test Case 1 — Time Zero

GoogleTest name:

```text
VER_FRM_004_MCItoMCMF.TimeZero
```

## Fixed verification dataset and pass/fail rule

MCI r=(1000,2000,3000), v=(10,20,30), t=0. Reference r unchanged; v=(10.0053234,19.9973383,30). PASS: common bounds.

# Test Case 2 — Quarter Turn Principal Axis

GoogleTest name:

```text
VER_FRM_004_MCItoMCMF.QuarterTurnPrincipalAxis
```

## Fixed verification dataset and pass/fail rule

t=pi/(2 omegaMoon), MCI r=(R,0,0), v=0. Reference fixed r=(0,-R,0), v=(-4.62443758,0,0). PASS: common bounds.

# Test Case 3 — Half Turn Principal Axis

GoogleTest name:

```text
VER_FRM_004_MCItoMCMF.HalfTurnPrincipalAxis
```

## Fixed verification dataset and pass/fail rule

t=pi/omegaMoon, MCI r=(R,0,0), v=(0,omegaMoon R,0). Reference fixed r=(-R,0,0), v=0. PASS: common bounds.

# Test Case 4 — Arbitrary Angle And State

GoogleTest name:

```text
VER_FRM_004_MCItoMCMF.ArbitraryAngleAndState
```

## Fixed verification dataset and pass/fail rule

t=123456.789; MCI r=(1000000,-200000,300000), v=(100,-50,25). Reference fixed r=(881948.899141719681211,-512021.619956334237475,300000); v=(77.150354272334468,-81.944449893930449,25). PASS: common bounds.

# Test Case 5 — Quarter Turn Fixed Point

GoogleTest name:

```text
VER_FRM_004_MCMFtoMCI.QuarterTurnFixedPoint
```

## Fixed verification dataset and pass/fail rule

t=pi/(2 omegaMoon); fixed r=(0,R,0), v=0. Reference MCI r=(-R,0,0), v=(0,-4.62443758,0). PASS: common bounds.

# Test Case 6 — Moon Fixed Point Follows Positive Lunar Rotation

GoogleTest name:

```text
VER_FRM_004_MCMFtoMCI.MoonFixedPointFollowsPositiveLunarRotation
```

## Fixed verification dataset and pass/fail rule

t=pi/(2 omegaMoon); fixed r=(R,0,0), v=0. Reference MCI r=(0,R,0), v=(-omegaMoon R,0,0). PASS: common bounds; explicitly rejects the inverted lunar rotation sign independently of roundtrip consistency.

# Test Case 7 — MCIto MCMFto MCI

GoogleTest name:

```text
VER_FRM_004_Roundtrip.MCItoMCMFtoMCI
```

## Fixed verification dataset and pass/fail rule

t=345678.9; original inertial r=(1200000,-450000,275000), v=(250,125,-30); same epoch for both conversions. PASS: reconstruct original within common bounds.

# Test Case 8 — MCMFto MCIto MCMF

GoogleTest name:

```text
VER_FRM_004_Roundtrip.MCMFtoMCItoMCMF
```

## Fixed verification dataset and pass/fail rule

t=765432.1; original fixed r=(-800000,900000,150000), v=(-75,40,12); same epoch both directions. PASS: reconstruct original within common bounds.

# Verification Summary

All 8 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-004_MCI_MCMF.cpp](VER-FRM-004_MCI_MCMF.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_004
```

# Scope of Evidence

Constant-rate lunar rotation around the specified axis, not lunar ephemerides, libration or gravity propagation.
