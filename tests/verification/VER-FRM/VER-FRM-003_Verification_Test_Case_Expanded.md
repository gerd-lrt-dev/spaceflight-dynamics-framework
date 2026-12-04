# VER-FRM-003 — ENU Basis and Local Transformations

## Objective

Verify the landing-site local East-North-Up basis, deterministic near-pole fallback and local position/velocity mapping.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
\mathbf e=(-\sin\lambda,\cos\lambda,0)^T,\quad
\mathbf n=(-\sin\varphi\cos\lambda,-\sin\varphi\sin\lambda,\cos\varphi)^T,
\]
\[
\mathbf u=(\cos\varphi\cos\lambda,\cos\varphi\sin\lambda,\sin\varphi)^T,
\quad B=[\mathbf e\ \mathbf n\ \mathbf u].
\]
\[
\mathbf r_F=\mathbf r_o+B\mathbf r_L,\quad
\mathbf v_F=\mathbf v_o+B\mathbf v_L,\quad
\mathbf r_L=B^T(\mathbf r_F-\mathbf r_o),\quad
\mathbf v_L=B^T(\mathbf v_F-\mathbf v_o).
\]
The nominal basis is right-handed: each vector has unit norm, pairwise dot products vanish, and the cross product of East and North equals Up. The near-pole test uses the documented fallback instead of the nominal east direction.

# Common Reference Configuration

MCMF origin obtained from MSC; velocity offsets supplied explicitly in local-state cases. Basis tolerance 1e-12, Cartesian 1e-6 m, near-pole basis/orthonormality 1e-10. Direct local velocity references use 1e-9 m/s; roundtrips use 1e-12 m/s. All basis tests additionally check norms, pairwise dot products and handedness.

# Test Case 1 — Equator Prime Meridian

GoogleTest name:

```text
VER_FRM_003_ENUBasis.EquatorPrimeMeridian
```

## Fixed verification dataset and pass/fail rule

Site (0,0,0); origin (R,0,0); E=(0,1,0), N=(0,0,1), U=(1,0,0). PASS: origin and basis tolerances, orthonormality and handedness.

# Test Case 2 — Equator Longitude90

GoogleTest name:

```text
VER_FRM_003_ENUBasis.EquatorLongitude90
```

## Fixed verification dataset and pass/fail rule

Site (0,pi/2,0); origin (0,R,0); E=(-1,0,0), N=(0,0,1), U=(0,1,0). PASS: common origin and basis bounds, orthonormality and handedness.

# Test Case 3 — Non Zero Latitude Longitude

GoogleTest name:

```text
VER_FRM_003_ENUBasis.NonZeroLatitudeLongitude
```

## Fixed verification dataset and pass/fail rule

Site (30 deg,45 deg,0). E=(-0.7071067811865475,0.7071067811865476,0); N=(-0.3535533905932737,-0.3535533905932737,0.8660254037844387); U=(0.6123724356957946,0.6123724356957945,0.5). PASS: components and orthonormality/handedness within 1e-12.

# Test Case 4 — Near Pole Fallback

GoogleTest name:

```text
VER_FRM_003_ENUBasis.NearPoleFallback
```

## Fixed verification dataset and pass/fail rule

Site (89.999 deg,45 deg,100 m). Frozen fallback basis:

```text
U = (1.2341341494268912e-05,
     1.2341341494268910e-05, 0.9999999998476913)
E = (0, -0.9999999999238456, 1.2341341495208715e-05)
N = (0.9999999999238456, -1.5230870989059363e-10,
     -1.2341341493329110e-05)
```

PASS: component and orthonormality/handedness bounds 1e-10.

# Test Case 5 — ENUto MCMFPosition And Velocity

GoogleTest name:

```text
VER_FRM_003_LocalTransformation.ENUtoMCMFPositionAndVelocity
```

## Fixed verification dataset and pass/fail rule

Site (30 deg,45 deg,0); origin velocity (1,2,3) m/s; local r=(100,200,300) m, v=(4,-5,6) m/s. Frozen MCMF r=(1063978.160152337,1064119.581508575,869023.205080757) m; v=(3.6135744423949463,10.270428691887325,1.6698729810778060) m/s. PASS: component errors <=1e-6 m and <=1e-9 m/s. These are the executable reference values, not the differently rounded source comment.

# Test Case 6 — MCMFto ENUPosition And Velocity

GoogleTest name:

```text
VER_FRM_003_LocalTransformation.MCMFtoENUPositionAndVelocity
```

## Fixed verification dataset and pass/fail rule

Same site and origin velocity as TC5. Input fixed r=(1063978.160152337,1064119.581508575,869023.205080757) m, v=(3.613574442394,10.270428690758,1.669872981078) m/s. Reference local r=(100,200,300), v=(4,-5,6). PASS: 1e-6 m, 1e-9 m/s per component. The fixed velocity input differs slightly from TC5's frozen expected vector; it is retained as implemented.

# Test Case 7 — ENUto MCMFto ENU

GoogleTest name:

```text
VER_FRM_003_Roundtrip.ENUtoMCMFtoENU
```

## Fixed verification dataset and pass/fail rule

Site (30 deg,45 deg,250 m), origin velocity (-2,3,1.5); original local r=(125,-80,450), v=(-3,7,2). PASS: reconstruct original state within 1e-6 m and 1e-12 m/s per component.

# Test Case 8 — MCMFto ENUto MCMF

GoogleTest name:

```text
VER_FRM_003_Roundtrip.MCMFtoENUtoMCMF
```

## Fixed verification dataset and pass/fail rule

Site (-20 deg,70 deg,500 m), origin velocity (5,-4,2); original fixed r=origin.position+(250,-125,75), v=(-8,6,4). PASS: reconstruct original state within 1e-6 m and 1e-12 m/s per component.

# Verification Summary

All 8 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-003_ENU.cpp](VER-FRM-003_ENU.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_003
```

# Scope of Evidence

Static basis and offset-vector mapping, not time derivatives of a moving ENU basis. Fallback is verified only for the selected near-pole input.
