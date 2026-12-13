# Gantry crane control

This part of the predictive control coursework was physically deployed on a **small-scale laboratory gantry crane carrying a suspended metal ball**. The crane moved along two horizontal axes, with the ball acting as a pendulum. Moving quickly could excite payload swing, so the controller had to balance positioning speed, swing suppression, and actuator effort.

The deployment code was supplied for the lab. I hand-tuned the controller settings during an interactive session on the physical crane.

## Task

The [lab assessment](docs/lab-handout.pdf) required the crane to:

- Move from `(0, 0)` to `(0.3, 0.3)` metres within 6 seconds.
- Stay within ±0.02 m of the target for at least 4 seconds.
- Keep both payload swing angles within ±20°.

The experiments explored how prediction horizon, sampling rate, cost weights, and hard or soft constraints affected tracking, oscillation, and computation time.

## Control formulation

A cart–pendulum model was linearised about the stationary, vertically hanging equilibrium and discretised to obtain

$$
x_{k+1} = A x_k + B u_k,
$$

where the state contains horizontal positions, velocities, swing angles, and angular velocities. The two inputs drive the horizontal crane axes. This model lets the controller predict how trolley motion will affect both position and payload swing.

At each control step, a finite-horizon LQR problem penalises tracking error and input effort. $x_t$ is the target state and $k$ indexes the prediction horizon:

$$
\min_{x,u}
 (x_N-x_t)^\top P(x_N-x_t)
 + \sum_{k=0}^{N-1}
 \left((x_k-x_t)^\top Q(x_k-x_t) + u_k^\top R u_k\right).
$$

Position and swing weights encourage accurate movement with limited oscillation; input weights moderate control effort. The terminal penalty accounts for the predicted state at the end of the horizon. The saved deployment configurations use a one-second prediction horizon and replan at 20 Hz, applying only the first action before measuring the state again.

Substituting the predicted dynamics into the cost gives a quadratic problem in the input sequence. Without constraints, its solution is a linear feedback law. The constrained formulation adds bounds on displacement, swing angles, and motor commands:

$$
\begin{aligned}
x_{\ell} &\le x_k \le x_h,
&& \forall k \in \{0,1,\ldots,N\}, \\
u_{\ell} &\le u_k \le u_h,
&& \forall k \in \{0,1,\ldots,N-1\}.
\end{aligned}
$$

Hard bounds must be satisfied by the predicted trajectory. The soft-constraint formulation adds nonnegative slack variables and both quadratic and $\ell_1$ penalties:

$$
\min_{x,u,s}
 (x_N-x_t)^\top P(x_N-x_t)
 + \sum_{k=0}^{N-1}
 \left(
 (x_k-x_t)^\top Q(x_k-x_t) + u_k^\top R u_k
 + s_{k+1}^\top S s_{k+1} + \rho\lVert s_{k+1}\rVert_1
 \right),
$$

subject to the same hard input bounds and

$$
x_{\ell}-s_k \le x_k \le x_h+s_k,
\qquad s_k \ge 0,
\qquad \forall k \in \{1,2,\ldots,N\}.
$$

Here $\rho \ge 0$ is the penalty parameter and $S$ is positive semidefinite. This allows a trade-off between tracking performance and state-constraint violation while retaining hard input limits.

## Outcome

The work combined practical tuning of supplied predictive controllers with deployment on the physical crane. Both unconstrained and constrained deployment configurations are retained, alongside the supporting model derivation and virtual lab.

Measured hardware trajectories, settling times, and peak swing angles were not saved in this repository. The assessment criteria above are therefore stated as targets, rather than claimed experimental results.
