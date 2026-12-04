# VER-FRM-005 — SBF and MCI Attitude Transformation

## Objective

Verify the production quaternion-based spacecraft body-fixed to Moon-centered inertial transformation convention, inverse mappings and full state offset transformation.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
q=(w,x,y,z),\qquad \|q\|=1,\qquad
\mathbf a_I=q(0,\mathbf a_B)q^{-1}.
\]
Here the vector part of the quaternion product defines the rotated vector. The inverse uses the conjugate of the unit quaternion. Both quaternion signs represent the same rotation.
\[
\mathbf r_I=\mathbf r_o+R(q)\mathbf r_B,\quad
\mathbf v_I=\mathbf v_o+R(q)\mathbf v_B,
\]
\[
\mathbf r_B=R(q)^T(\mathbf r_I-\mathbf r_o),\quad
\mathbf v_B=R(q)^T(\mathbf v_I-\mathbf v_o).
\]
The velocity mapping here is an offset-vector transformation, not a differentiation of rotating body-frame position.

# Common Reference Configuration

Production CoordinateTransformer; right-handed active rotation SBF to MCI; quaternion order w,x,y,z. The makeBodyFrame helper sets origin position and velocity to zero unless specified otherwise. Vector component tolerance 1e-12; full state component tolerance 1e-9 in m or m/s.

# Test Case 1 — Identity Quaternion

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.IdentityQuaternion
```

## Fixed verification dataset and pass/fail rule

Use identity q. Transform the three SBF Cartesian unit vectors to MCI and transform MCI vector (1,2,3) to SBF. PASS: each output equals its input within 1e-12 per component.

# Test Case 2 — Positive90Deg About X

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.Positive90DegAboutX
```

## Fixed verification dataset and pass/fail rule

q from +pi/2 about +X. Transform all three basis vectors. Reference: X -> X, Y -> Z, Z -> -Y. PASS: component errors <=1e-12.

# Test Case 3 — Positive90Deg About Y

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.Positive90DegAboutY
```

## Fixed verification dataset and pass/fail rule

q from +pi/2 about +Y. Reference: X -> -Z, Y -> Y, Z -> X. PASS: all three rotated basis vectors within 1e-12 per component.

# Test Case 4 — Positive90Deg About Z

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.Positive90DegAboutZ
```

## Fixed verification dataset and pass/fail rule

q from +pi/2 about +Z. Reference: X -> Y, Y -> -X, Z -> Z. PASS: all three rotated basis vectors within 1e-12 per component.

# Test Case 5 — Arbitrary Normalized Quaternion

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.ArbitraryNormalizedQuaternion
```

## Fixed verification dataset and pass/fail rule

Normalize q=(0.7,0.2,-0.3,0.6). Its frozen analytical rotation matrix is

\[
R=\begin{bmatrix}
0.0816326530612246&-0.979591836734694&-0.183673469387755\\
0.734693877551020&0.183673469387755&-0.653061224489796\\
0.673469387755102&-0.0816326530612245&0.734693877551020
\end{bmatrix}.
\]

Input SBF vector (2,-3,4); expected MCI vector (2.367346938775510,-1.693877551020408,4.530612244897959). PASS: each output component within 1e-12 of the frozen reference.

# Test Case 6 — Quaternion Sign Equivalence

GoogleTest name:

```text
VER_FRM_005_QuaternionConvention.QuaternionSignEquivalence
```

## Fixed verification dataset and pass/fail rule

Normalize q=(0.7,0.2,-0.3,0.6), form -q by negating all components. Transform SBF vector (3,-5,7) with each quaternion. PASS: rotated results agree within 1e-12 per component.

# Test Case 7 — MCIto SBFReconstructs Original Vector

GoogleTest name:

```text
VER_FRM_005_InverseTransformation.MCItoSBFReconstructsOriginalVector
```

## Fixed verification dataset and pass/fail rule

q from pi/3 about normalized (1,2,3); original SBF vector (7,-4,2). Transform to MCI then back to SBF. PASS: original vector recovered within 1e-12 per component.

# Test Case 8 — SBFto MCIPosition And Velocity

GoogleTest name:

```text
VER_FRM_005_StateTransformation.SBFtoMCIPositionAndVelocity
```

## Fixed verification dataset and pass/fail rule

q from pi/2 about +Z; origin position (1000,2000,3000) m, velocity (10,20,30) m/s; local r=(100,200,300) m, v=(4,5,6) m/s. Reference MCI r=(800,2100,3300), v=(5,24,36). PASS: component errors <=1e-9.

# Test Case 9 — MCIto SBFPosition And Velocity

GoogleTest name:

```text
VER_FRM_005_StateTransformation.MCItoSBFPositionAndVelocity
```

## Fixed verification dataset and pass/fail rule

Same frame as TC8; input MCI r=(800,2100,3300), v=(5,24,36). Reference SBF r=(100,200,300), v=(4,5,6). PASS: component errors <=1e-9.

# Test Case 10 — SBFto MCIto SBF

GoogleTest name:

```text
VER_FRM_005_Roundtrip.SBFtoMCItoSBF
```

## Fixed verification dataset and pass/fail rule

q from angle 0.73 rad about normalized (1,-2,0.5); origin r=(-500,1200,350), v=(8,-3,1.5). Original local r=(25,-60,110), v=(-4,9,2). Convert to MCI and back. PASS: original state within 1e-9 per component.

# Verification Summary

All 10 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-005_SBF_MCI.cpp](VER-FRM-005_SBF_MCI.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_005
```

# Scope of Evidence

Static unit-quaternion convention and state-vector mappings; no dynamic attitude integration, non-unit-quaternion handling or angular-velocity transport of material points is verified here.
