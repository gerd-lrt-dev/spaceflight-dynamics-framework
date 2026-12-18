# VER-NUM-001 — Numerical Stability and Convergence

| Attribute | Value |
|---|---|
| Task | T10 / [#74](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/issues/74) |
| Verification type | Analytical / numerical verification |
| Status | Draft — pending technical review |
| Baseline | SDF Light v0.1, production EulerIntegrator |
| Related verification | [T21 / VER-NUM-001A](https://github.com/gerd-lrt-dev/spaceflight-dynamics-framework/issues/90), release evidence for #48 |
| Target directory | `tests/verification/VER-NUM/` |

## 1. Objective

Quantify drift and timestep sensitivity over a fixed physical duration. Separate roundoff in analytically exact updates from truncation error in time-dependent translation and attitude propagation. All limits below are proposed acceptance criteria. No measurements have been taken.

Exercise the production [EulerIntegrator](../../../backend/src/Integrators/eulerIntegrator.cpp) directly in headless GoogleTest/CTest runs. Prescribe accelerations and body rates to isolate integration errors. Gravity, torque dynamics, controllers and the simulation scheduler are outside this test. T21 may supply the constant-acceleration evidence if its inputs and checks match TC02. Keep its contributor scaffold independent.

## 2. Common setup

Use double precision, SI units, an inertial translation frame and body-frame angular rates. Start each run from fresh state at $t=0$. Set $T=1000$ s and use integer step indices $n=0,\ldots,N-1$ with $t_n=nh$. Evaluate references independently at each sample using closed forms. Avoid accumulating the reference clock.

| Step $h$ (s) | Steps $N$ | Final time (s) |
|---:|---:|---:|
| 0.200 | 5,000 | 1,000 |
| 0.100 | 10,000 | 1,000 |
| 0.050 | 20,000 | 1,000 |
| 0.025 | 40,000 | 1,000 |

Compute both translation updates from the same pre-step state. Call `integrateSecondOrder` for position and `integrateFirstOrder` for velocity before replacing either input.

$$
\mathbf r_{n+1}=\mathbf r_n+h\mathbf v_n+\tfrac12 h^2\mathbf a(t_n),
\qquad
\mathbf v_{n+1}=\mathbf v_n+h\mathbf a(t_n).
$$

Record maximum and final Euclidean errors against the analytical trajectory for position and velocity. For positive final errors above the roundoff floor, compute the observed order for each adjacent pair.

$$
p(h)=\log_2\left(E(h)/E(h/2)\right).
$$

## 3. Test cases

### TC01 — Long-duration free translation

Set $\mathbf r_0=(100,-200,50)$ m, $\mathbf v_0=(1.2,-0.7,0.3)$ m/s and $\mathbf a=0$. Compare every sample with $\mathbf r(t)=\mathbf r_0+t\mathbf v_0$ and $\mathbf v(t)=\mathbf v_0$.

**Pass** if velocity is unchanged and maximum position error is at most $10^{-8}$ m for every step size.

### TC02 — Constant acceleration

Reuse TC01 initial conditions with $\mathbf a=(0.1,-0.04,0.02)$ m/s².

$$
\mathbf v(t)=\mathbf v_0+t\mathbf a,\qquad
\mathbf r(t)=\mathbf r_0+t\mathbf v_0+\tfrac12t^2\mathbf a.
$$

At $T$, expect $(51300,-20900,10350)$ m and $(101.2,-40.7,20.3)$ m/s.

**Pass** if maximum position and velocity errors stay within $10^{-6}$ m and $10^{-9}$ m/s respectively. TC01 and TC02 are exact in real arithmetic. Do not require monotonic error reduction. The limits allow accumulated double-precision rounding over 40,000 updates at the stated scales.

### TC03 — Time-dependent acceleration

Start at rest at the origin. Prescribe $a_x(t)=jt$ with constant jerk $j=10^{-4}$ m/s³. Keep the other components zero. Sample acceleration at the start of each step.

$$
v_x(t)=jt^2/2,\qquad x(t)=jt^3/6.
$$

Integrating the difference between the ramp and its piecewise constant approximation gives the following signed deficits (reference minus numerical result).

$$
D_v=\frac{jTh}{2},\qquad
D_x=j\left(\frac{T^2h}{4}-\frac{Th^2}{12}\right).
$$

| $h$ (s) | Predicted $D_x$ (m) | Predicted $D_v$ (m/s) |
|---:|---:|---:|
| 0.200 | 4.999666667 | 0.01000 |
| 0.100 | 2.499916667 | 0.00500 |
| 0.050 | 1.249979167 | 0.00250 |
| 0.025 | 0.624994792 | 0.00125 |

**Pass** if both signed final deficits agree with the unrounded formulas within the TC02 absolute tolerances, transverse components remain zero and both observed orders lie in $[0.99,1.01]$ for all three refinements. The leading error is linear in $h$ for both quantities.

### TC04 — Constant principal-axis rotation

Start with the identity quaternion in scalar-first notation. Prescribe $\boldsymbol\omega=(0,0,0.1)$ rad/s about the body z-axis. Call `integrateQuaternion` once per step without additional normalization. The attitude maps body coordinates to inertial coordinates.

$$
q_{ref}(t)=(\cos(\omega t/2),0,0,\sin(\omega t/2)),\qquad \omega=0.1.
$$

Compute $q_e=q_{ref}^{-1}q_n$ and the sign-invariant shortest angular distance $2\operatorname{atan2}(\|\mathrm{vec}(q_e)\|,|\mathrm{scalar}(q_e)|)$.

**Pass** if the maximum angular distance stays below 0.2° and the absolute x and y quaternion components stay below $10^{-12}$ throughout each run. The proposed angular ceiling rounds up the coarsest predicted drift in TC06.

### TC05 — Quaternion norm preservation

Use the raw output of every TC04 step. Record the maximum of $|\|q_n\|_2-1|$ and its step index.

**Pass** if the maximum is at most $10^{-12}$ for each run. Normalization controls length independently of phase accuracy.

### TC06 — Accumulated phase convergence

For each consecutive pair form $d_n=q_n^{-1}q_{n+1}$. Flip its sign if its scalar component is negative. Sum $2\operatorname{atan2}(d_{n,z},d_{n,w})$ over all steps using compensated summation. This retains complete revolutions. Subtract the accumulated angle from $\omega T$ to obtain the signed lag.

Normalized Euler advances by $2\arctan(\omega h/2)$ per step. The predicted lag in radians is

$$
D_\varphi=\omega T-2N\arctan(\omega h/2)
=\frac{T\omega^3h^2}{12}+O(h^4).
$$

| $h$ (s) | Predicted final lag (degrees) |
|---:|---:|
| 0.200 | 0.19097447 |
| 0.100 | 0.04774577 |
| 0.050 | 0.01193658 |
| 0.025 | 0.00298415 |

**Pass** if each lag is positive, agrees with the unrounded prediction within $10^{-9}$ rad and yields $1.99\le p\le2.01$ for every refinement. The quadratic phase trend is specific to constant-axis, constant-rate propagation.

### TC07 — Deterministic repeatability

Run TC01–TC04 twice per step size with freshly initialized integrators in the same process, binary and floating-point environment. Compare every corresponding position, velocity and quaternion component by its double-precision bit pattern. Recompute TC05 and TC06 on both runs.

**Pass** if all state samples match exactly. Report the first differing step and component. Cross-platform bitwise equality is outside scope.

### TC08 — Numerical finiteness

Check all input states, prescribed derivatives, propagated components and derived metrics for finiteness before comparisons or reductions. Reject zero quaternion norms before inversion and nonpositive errors before logarithms.

**Pass** if every applicable check succeeds in both runs. Fail immediately with case, step size, sample index and offending quantity.

## 4. Evaluation and reporting

Record the tested commit, compiler, build flags, platform and CTest command. Report measured errors separately from predictions, including the worst sample, all adjacent orders, repeatability and finiteness. All applicable criteria must pass at every tested step size. Investigate discrepancies before changing tolerances or production code.

For a **proposed example budget** of 1 m position error and 0.01° attitude error after 1,000 s, only 0.025 s among the tested candidates is predicted to satisfy both TC03 and TC06. Confirm this against measurements before recommending a step size. Report separately if no candidate qualifies. This budget is a review assumption, not a mission requirement.

Publish measured results and the qualified timestep guidance in the website Verification section after review. These prescribed trajectories cannot establish general orbital stability, energy conservation or accuracy under coupled dynamics. Retain the analytical trajectories for future RK4 comparisons and reassess the method-specific error formulas separately.
