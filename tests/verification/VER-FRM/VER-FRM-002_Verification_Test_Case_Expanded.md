# VER-FRM-002 — MCMF and Moon Surface Coordinates

## Objective

Verify spherical lunar coordinate conversions in both directions, including poles, longitude equivalence and geometry roundtrips.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
\rho=\sqrt{x^2+y^2+z^2},\quad
\varphi=\arcsin(z/\rho),\quad\lambda=\operatorname{atan2}(y,x),
\quad h=\rho-R_M.
\]
\[
\mathbf r_F=(R_M+h)
\begin{bmatrix}\cos\varphi\cos\lambda\\\cos\varphi\sin\lambda\\\sin\varphi\end{bmatrix}.
\]
Longitude is undefined at the exact poles. The meridians at positive and negative pi are physically equivalent. MSC does not encode velocity.

# Common Reference Configuration

Spherical Moon, R = 1737400 m; angles in radians internally (degrees below are converted using pi/180); altitude and Cartesian tolerance 1e-6 m, angular tolerance 1e-12 rad, near-pole angular tolerance 1e-10 rad. Where zero velocity norm is checked, the code uses the numerical tolerance 1e-6 in m/s.

# Test Case 1 — Reference Geometry

GoogleTest name:

```text
VER_FRM_002_MCMFtoMSC.ReferenceGeometry
```

## Fixed verification dataset and pass/fail rule

Six MCMF inputs, all with zero velocity. Evaluate MCMFtoMSC.

| Subcase | Cartesian position (m) | Reference (latitude, longitude, altitude) |
|---|---|---|
| 1 | (R,0,0) | (0,0,0) |
| 2 | (0,R,0) | (0,+pi/2,0) |
| 3 | (0,0,R) | (+pi/2, undefined,0) |
| 4 | (R+1000,0,0) | (0,0,1000 m) |
| 5 | (0,-R,0) | (0,-pi/2,0) |
| 6 | (0,0,-R) | (-pi/2, undefined,0) |

PASS: all defined angles and altitudes within the common tolerances; longitude is not asserted at poles.

# Test Case 2 — Longitude Wraparound

GoogleTest name:

```text
VER_FRM_002_MCMFtoMSC.LongitudeWraparound
```

## Fixed verification dataset and pass/fail rule

MSC (0,pi,0) -> MCMF -> MSC. Reference position (-R,0,0), velocity norm zero; reconstructed latitude and altitude zero, absolute longitude pi. PASS: Cartesian/zero velocity 1e-6, angles 1e-12, altitude 1e-6.

# Test Case 3 — Near Pole Numerical Behavior

GoogleTest name:

```text
VER_FRM_002_MCMFtoMSC.NearPoleNumericalBehavior
```

## Fixed verification dataset and pass/fail rule

MSC (89.999 deg,45 deg,100 m); expected MCMF position (21.443080846292236,21.443080846292236,1737499.9997353635) m. Transform back to MSC. PASS: Cartesian components within 1e-6 m, reconstructed angles within 1e-10 rad and altitude within 1e-6 m.

# Test Case 4 — Reference Geometry

GoogleTest name:

```text
VER_FRM_002_MSCtoMCMF.ReferenceGeometry
```

## Fixed verification dataset and pass/fail rule

Evaluate MSCtoMCMF for the following three inputs.

| Subcase | MSC (lat,lon,h) | Expected position (m) |
|---|---|---|
| 9 | (0,0,0) | (R,0,0) |
| 10 | (0,pi/2,0) | (0,R,0) |
| 11 | (30 deg,45 deg,500 m) | (1064242.0559957214,1064242.0559957214,868950) |

PASS: all components within 1e-6 m; velocity norm within 1e-6 m/s of zero.

# Test Case 5 — MCMFto MSCto MCMF

GoogleTest name:

```text
VER_FRM_002_Roundtrip.MCMFtoMSCtoMCMF
```

## Fixed verification dataset and pass/fail rule

Use Cartesian reference from subcase 11 and zero velocity; transform forward and back. PASS: original position recovered within 1e-6 m per component, zero velocity norm within 1e-6 m/s.

# Test Case 6 — MSCto MCMFto MSC

GoogleTest name:

```text
VER_FRM_002_Roundtrip.MSCtoMCMFtoMSC
```

## Fixed verification dataset and pass/fail rule

MSC (30 deg,45 deg,500 m) -> MCMF -> MSC. PASS: original angles within 1e-12 rad and altitude within 1e-6 m.

# Verification Summary

All 6 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-002_MCMFtoMSC.cpp](VER-FRM-002_MCMFtoMSC.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_002
```

# Scope of Evidence

Spherical geometry only; no ellipsoid, terrain, center singularity or arbitrary velocity preservation.
