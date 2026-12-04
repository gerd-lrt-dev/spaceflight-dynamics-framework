# VER-ROT-001 — Constant Principal-Axis Torque

## Objective

Verify angular acceleration, angular velocity and quaternion propagation under constant torque about the positive principal body x-axis.

# Verification Data Policy

Retrospective specification reconstructed from the registered C++ test at the baseline commit below. Analytical references and frozen values are distinguished from measured results. Unless stated otherwise, tolerances are inclusive absolute component bounds (`EXPECT_NEAR`). A roundtrip is consistency evidence, not an independent physical oracle. No new acceptance criteria are imposed on the existing implementation.

# Mathematical Reference

\[
\dot{\boldsymbol\omega}=\mathbf I^{-1}
[\boldsymbol\tau-\boldsymbol\omega\times(\mathbf I\boldsymbol\omega)].
\]
For principal-axis motion the cross product vanishes, hence
\[
\alpha_x=\frac{10}{100}=0.1\;\mathrm{rad/s^2},\qquad
\omega_x(t)=\alpha_xt,\qquad \theta_x(t)=\tfrac12\alpha_xt^2.
\]
\[
q(t)=(\cos(\theta_x/2),\sin(\theta_x/2),0,0).
\]

# Common Reference Configuration

SBF torque (10, 0, 0) N m; inertia diag(100, 200, 300) kg m²; zero initial angular acceleration and velocity; identity attitude (w,x,y,z), SBF-to-inertial convention. Production RigidBodyRotationalModel and EulerIntegrator; translation and sensor doubles. dt = 0.1 s, 100 steps.

# Test Case 1 — Matches Analytical Solution

GoogleTest name:

```text
VER_ROT_001_AxisTorque.MatchesAnalyticalSolution
```

## Purpose and procedure

At each step evaluate angular acceleration from current omega, propagate omega, then integrate attitude with updated omega. Evaluate terminal state at 10 s.

## Fixed verification dataset and pass/fail rule

**Reference:** Angular acceleration (0.1, 0, 0) rad/s²; omega (1, 0, 0) rad/s; angle 5 rad; q = (-0.8011436155, 0.5984721441, 0, 0); norm 1.

**PASS:** Componentwise angular acceleration and velocity tolerances 1e-12 in respective SI units; quaternion components 2.5e-2, norm 1e-12. The component tolerance accommodates first-order attitude integration.

# Verification Summary

All 1 registered GoogleTest case in this package must satisfy the stated assertions.

# Execution Evidence

- Source: [VER_ROT_001_AxisTorque.cpp](VER_ROT_001_AxisTorque.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- The maintainer reported 72/72 tests passing in the complete local CTest run following VER-ROT-002 implementation. No individual residuals or raw execution log were supplied for this reconstruction; the values above are reference data, not measured output.

```bash
ctest --test-dir build-tests --output-on-failure -R VER_ROT_001
```

# Scope of Evidence

Terminal principal-axis response only; nonlinear coupling is covered separately by VER-ROT-002. Quaternion component check uses the specified sign representative, not sign-invariant attitude distance.
