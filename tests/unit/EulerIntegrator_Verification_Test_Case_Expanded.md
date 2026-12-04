# EulerIntegrator — Unit Test Specification

## Objective

Verify the deterministic one-step arithmetic of the production EulerIntegrator for first-order and second-order vector updates.

# Verification Data Policy

Retrospective description of the existing unit tests, separate from the numbered VER packages. The expected values follow directly from the update equations. No additional tests or tolerances are introduced.

# Mathematical Reference

\[
\mathbf y_1=\mathbf y_0+\Delta t\,\dot{\mathbf y}_0,
\qquad
\mathbf r_1=\mathbf r_0+\Delta t\,\mathbf v_0+
\tfrac12\Delta t^2\mathbf a_0.
\]

# Common Reference Configuration

Use a fresh production EulerIntegrator and dt = 0.5 s in each test. GoogleTest EXPECT_DOUBLE_EQ checks each component using its floating-point ULP comparison, not a user-selected absolute tolerance.

# Test Case 1 — First-Order State

GoogleTest name:

```text
EulerIntegratorTest.IntegratesFirstOrderState
```

## Fixed verification dataset and pass/fail rule

Input value (1,2,3), derivative (2,3,4), dt=0.5; call integrateFirstOrder. Reference (2,3.5,5). PASS: all three EXPECT_DOUBLE_EQ assertions succeed.

# Test Case 2 — Second-Order State

GoogleTest name:

```text
EulerIntegratorTest.IntegratesSecondOrderState
```

## Fixed verification dataset and pass/fail rule

Position (1,2,3), velocity (2,0,-1), acceleration (4,2,6), dt=0.5; call integrateSecondOrder. Reference (2.5,2.25,3.25). PASS: all three EXPECT_DOUBLE_EQ assertions succeed.

# Verification Summary

Both unit tests must pass.

# Execution Evidence

- Source: [EulerIntegratorTest.cpp](EulerIntegratorTest.cpp).
- Reconstruction baseline: [799d3915](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/commit/799d39151c87e54ba42a709b142c3107e8dde7c2).
- Maintainer-reported complete local run: 72/72 tests passed. Raw log not supplied.

```bash
ctest --test-dir build-tests --output-on-failure -R EulerIntegratorTest
```

# Scope of Evidence

Single-step arithmetic only, not convergence, model correctness or quaternion integration.
