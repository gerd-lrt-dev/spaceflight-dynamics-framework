# VER-FRM-007 — Frame Robustness and Chained Roundtrips

## Objective

Verify consistency and finite numerical behavior of the implemented reference-frame transformations for chained mappings, repeated cycles and representative edge geometries.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Frozen references are not measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (GoogleTest EXPECT_NEAR). Roundtrips establish consistency, not independent physical truth. No new acceptance criteria are imposed.

# Mathematical Reference

\[
T_{B\to A}(T_{A\to B}(\mathbf s))\approx\mathbf s,\qquad
\mathbf s=(\mathbf r,\mathbf v).
\]
For repeated transformations at a fixed epoch,
\[
\mathbf s_{k+1}=T_{F\to I}(T_{I\to F}(\mathbf s_k)),\quad
k=0,\ldots,999.
\]
Acceptance concerns the final component-wise drift, with finite-state checks after every full cycle. A spherical coordinate mapping uses the geometry described by VER-FRM-002, not an arbitrary velocity-preserving state transform.

# Common Reference Configuration

CoordinateTransformer; spherical lunar geometry; MCI/MCMF rotation at specified epoch; SBF orientation from angle-axis quaternion. Position tolerance 1e-6 m, velocity 1e-9 m/s, angular 1e-10 rad, altitude 1e-6 m, repeated-cycle position tolerance 1e-5 m. Finite checks are explicit where noted. All states below use SI units; angles shown in degrees are converted to radians.

# Test Case 1 — MCIto MCMFto MCI

GoogleTest name:

```text
VER_FRM_007_Roundtrip.MCItoMCMFtoMCI
```

## Fixed verification dataset and pass/fail rule

t=456789.123 s; r=(1200000,-550000,325000), v=(275,-135,42). Transform to MCMF and back. PASS: intermediate and final states finite; reconstruct original within common position and velocity component tolerances.

# Test Case 2 — MCMFto MSCto MCMF

GoogleTest name:

```text
VER_FRM_007_Roundtrip.MCMFtoMSCtoMCMF
```

## Fixed verification dataset and pass/fail rule

Original r=(1064242.0559957214,1064242.0559957214,868950), v=0. Convert to MSC then MCMF. PASS: finite MSC and reconstructed state; original position recovered; reconstructed velocity zero within common bounds.

# Test Case 3 — MCMFto ENUto MCMF

GoogleTest name:

```text
VER_FRM_007_Roundtrip.MCMFtoENUtoMCMF
```

## Fixed verification dataset and pass/fail rule

Site (25 deg,-40 deg,120 m); origin velocity (2,-3,1); original MCMF r=origin.position+(300,-125,80), v=(-7,4,2.5). PASS: local and reconstructed states finite and original recovered within common bounds.

# Test Case 4 — SBFto MCIto SBF

GoogleTest name:

```text
VER_FRM_007_Roundtrip.SBFtoMCItoSBF
```

## Fixed verification dataset and pass/fail rule

Orientation angle 1.1 rad about normalized (1,-2,0.75); origin r=(5000,-1200,800), v=(12,-7,3.5); original SBF r=(42,-18,95), v=(-3,6,1.5). PASS: intermediate and reconstructed states finite and original recovered within common bounds.

# Test Case 5 — MCIto MCMFto ENUto MCMFto MCI

GoogleTest name:

```text
VER_FRM_007_ChainedMissionFrames.MCItoMCMFtoENUtoMCMFtoMCI
```

## Fixed verification dataset and pass/fail rule

t=250000 s; site (-15 deg,65 deg,0), origin MCMF velocity (0.5,-0.25,0.1); original MCI r=(1800000,250000,-350000), v=(110,-65,25). Run the indicated chain. PASS: ENU and reconstructed MCI finite; original state recovered within common bounds.

# Test Case 6 — MCI_MCMF_1000Cycles

GoogleTest name:

```text
VER_FRM_007_RepeatedCycles.MCI_MCMF_1000Cycles
```

## Fixed verification dataset and pass/fail rule

Fixed t=987654.321 s; original MCI r=(1450000,-625000,410000), v=(185,92,-31). Perform 1000 forward/inverse cycles at the same epoch. PASS: position and velocity finite after each cycle; final component drift <=1e-5 m and <=1e-9 m/s.

# Test Case 7 — High Altitude MSC

GoogleTest name:

```text
VER_FRM_007_EdgeCases.HighAltitudeMSC
```

## Fixed verification dataset and pass/fail rule

MSC (12.5 deg,-170 deg,500000 m); reference MCMF r=(-2151179.2785040005,-379310.94714122434,484261.9922251114). Convert back to MSC. PASS: fixed state finite, position within 1e-6 m; reconstructed angles within 1e-10 rad and altitude within 1e-6 m.

# Test Case 8 — Near Zero Altitude

GoogleTest name:

```text
VER_FRM_007_EdgeCases.NearZeroAltitude
```

## Fixed verification dataset and pass/fail rule

MSC (-33 deg,120 deg,1e-6 m). Convert to fixed frame and back. PASS: fixed state finite; angles within 1e-10 rad, altitude within 1e-6 m. This checks an absolute bound, not relative accuracy of micrometre altitude.

# Test Case 9 — Near Pole

GoogleTest name:

```text
VER_FRM_007_EdgeCases.NearPole
```

## Fixed verification dataset and pass/fail rule

MSC (89.999 deg,-135 deg,50 m); construct MCMF and ENU frame, reconstruct MSC. PASS: fixed state and each ENU basis vector finite; angles within 1e-10 rad and altitude within 1e-6 m.

# Test Case 10 — Longitude Wraparound

GoogleTest name:

```text
VER_FRM_007_EdgeCases.LongitudeWraparound
```

## Fixed verification dataset and pass/fail rule

Compare MSC (0,+pi,100 m) and (0,-pi,100 m). PASS: both fixed states finite; positions equal within 1e-6 m; reconstructed absolute longitude agrees with pi within 1e-10 rad.

# Test Case 11 — Representative Outputs Remain Finite

GoogleTest name:

```text
VER_FRM_007_Robustness.RepresentativeOutputsRemainFinite
```

## Fixed verification dataset and pass/fail rule

MCI r=(1900000,-750000,425000), v=(220,80,-15), epoch 400000 s. Compute MCMF, MSC, ENU and LVLH. SBF orientation angle 0.9 rad about normalized (0.5,1,-0.25), origin equal to inertial input; transform state with r offset (100,-50,25), v offset (1,2,-1). PASS: MCMF and SBF states, MSC scalars and all ENU/LVLH basis components finite. No independent numerical reference is asserted in this case.

# Verification Summary

All 11 registered GoogleTests must satisfy their specified bounds.

# Execution Evidence

- Source: [VER-FRM-007_Robustness.cpp](VER-FRM-007_Robustness.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local CTest result after VER-ROT-002: 72/72 tests passed. Individual residuals and the raw log were not supplied; listed data are reference values, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_FRM_007
```

# Scope of Evidence

Selected numerical edge cases and consistency checks, not exhaustive singularity coverage, error growth over physical time or proof that paired transforms are independently correct. Physical sign conventions and independent geometric references are covered by the dedicated frame cases.
