# Predictive control coursework: quadrotor and gantry crane

MATLAB coursework implementing nonlinear model predictive control for a quadrotor moving from a start point to a target inside a constrained flight region. Part 1 considers a rotated rectangular box and nominal plant parameters. Part 2 adds elliptical cylinder obstacles and uncertain plant parameters.

The coursework also included **physical deployment on a small-scale gantry crane carrying a suspended metal ball**. Its deployment code was supplied and hand-tuned during an interactive laboratory session. The [crane summary](crane/README.md) describes the task and control formulation; the deployment code, lab framework, and supporting exercises are in `crane/`.

The controller must keep four normalized rotor inputs in `[0, 1]`, respect an integrated thrust budget above hover, reach the target cube by `Tt`, and remain there for `Te`. It receives 12 measured states describing position, orientation, linear velocity, and angular velocity. The coordinate convention uses **negative z for height above the ground**.

The [Part 1 report](docs/reports/part1.pdf) and [Part 2 report](docs/reports/part2.pdf) discuss Euler and RK4 prediction methods alongside the MPC formulations and implementation choices. Part 1 covers nominal flight with box and thrust limits. Part 2 extends the formulation to obstacle avoidance and uncertain plant parameters. The assignment brief is in [CW_description](docs/CW_description.pdf).

## Part 2 simulation result

The Optimization Toolbox controller completed the five-obstacle course with **0 constraint violations**. The course analysis reported:

| Metric | Result | Requirement |
| --- | --- | --- |
| Settling time at target | 1.46 s | At most 5 s |
| Integrated thrust deviation from hover | 0.0163141 | At most 0.2 |
| Constraint violations | 0 | 0 |
| Total computation time | 35.77 s | 90 s assessment budget |

Computation time includes setup and all controller calls and depends on the MATLAB environment and hardware.

Run this example with:

```matlab
p2opt = runCoursework(2, 'optimization', 'EllipseSet', 'five');
```

**Course trajectory**

| Top-down view | Side view |
| :---: | :---: |
| [![Top-down view of the quadrotor trajectory between the elliptical obstacles](docs/images/part2-optimization-trajectory-top-down.png)](docs/images/part2-optimization-trajectory-top-down.png) | [![Side view showing the quadrotor trajectory and its change in height](docs/images/part2-optimization-trajectory-side-on.png)](docs/images/part2-optimization-trajectory-side-on.png) |

White lines mark the rectangular flight region; red volumes are the elliptical keep-out regions; the blue dotted line is the quadrotor trajectory. The top-down view shows the route between obstacles, while the side view shows the change in height.

TODO: Saved trajectories to C:\Users\jjluh\Documents\Uni\Y4\MPC\Predictive Control 2025 Students - Backup\results\part2-optimization\tpdde94ae8_c74d_4c69_9a38_d14ffe77a135\results.mat
 Simulated time: 6.020000
 Settling time requirement (Tt): 5s
 Time taken for the state to get settled at target: 1.46s
 Nondimensional thrust away from hover used by Tt+Te: 0.0163141
 Thrust constraint: 0.2
 
 Total violations: 0
 Box lateral violations: 
 Box heights violations: 
 Ellipse violations: 
 Inputs violated: 
  (information only) Total computational time(s): 35.7736s
  (information only) Setup time(s): 0.0040688s
  (information only) MPC function time(s): 35.7695s

<details>
<summary>Full system response and controller outputs</summary>

[![Part 2 position, velocity, attitude, rotor inputs, thrust-budget metric and controller computation time](docs/images/part2-optimization-outputs.png)](docs/images/part2-optimization-outputs.png)

Select any image to view it at full resolution.

</details>

## Controllers

Both toolbox approaches follow the same overall nonlinear MPC design: predict the quadrotor's motion, optimize a future sequence of rotor inputs, apply the first input, and repeat at the next sample. Their implementations differ in prediction methods, constraint handling, and tuning, as summarized below.

- **MPC Toolbox:** define the prediction model, cost, and constraints through `nlmpc` callbacks, then calculate each move with `nlmpcmove`.
- **Optimization Toolbox:** assemble the input sequence, state predictions, cost, and constraints explicitly, then solve with `fmincon`.

| Part | MPC implementation | Main features |
| --- | --- | --- |
| 1 | [MPC Toolbox](controllers/part1/mpc_toolbox.m) | RK4 predictions; hard box and thrust constraints. |
| 1 | [Optimization Toolbox: submitted (Euler)](controllers/part1/optimization_toolbox.m) | Rotor-input bounds active; box and thrust inequalities disabled. |
| 1 | [Optimization Toolbox: follow-up (RK4)](controllers/part1/optimization_toolbox_fixed.m) | Hard box and thrust constraints; warm starts. |
| 2 | [MPC Toolbox](controllers/part2/mpc_toolbox.m) | Parameter estimation; soft box, obstacle, and thrust penalties. |
| 2 | [Optimization Toolbox](controllers/part2/optimization_toolbox.m) | Bounded parameter estimation; soft box, obstacle, and thrust penalties, plus hard outer box limits. |

Each controller file contains two entry functions and their helpers:

- `param = mySetup(shape)` runs once before the simulation. The `shape` struct describes the course geometry, start and target points, target tolerance, timing requirements, and thrust budget. It returns `param`, a struct containing the controller settings, model parameters, and course information.
- `u = myMPController(param, y)` runs at each control sample. It receives the setup information in `param` and the 12 measured states in `y`: position, orientation, linear velocity, and angular velocity. It returns `u`, a four-element vector of normalized rotor inputs in `[0, 1]`.

`runCoursework` extracts these functions into a separate directory for each simulation.

## Control approach

Part 1 uses nominal quadrotor dynamics. Part 2 accounts for plant parameters within **±10%** of their nominal values by estimating eight physical parameters from the complete input/state history. The hover input is `m*g/(4*k*omegaMax2)` per rotor ( $\sim$ 0.4730 nominally). The equations of motion are given in the [quadrotor dynamics derivation (PDF)](Core/Model/QuadrotorStateEquationsDerivation.pdf).

### Part 1: prediction and constraint handling

`optimization_toolbox.m` was the Part 1 submission. Its box and thrust inequalities were disabled because they broke the implementation. Without them, RK4 produced more constraint violations than Euler, so the submission used Euler predictions ([Part 1 report, Section VI](docs/reports/part1.pdf)).

`optimization_toolbox_fixed.m` was completed after the Part 1 submission, before starting Part 2. It corrected the inequality constraints and restored RK4, with hard box and thrust limits.

The MPC Toolbox implementation uses RK4 with active hard box and thrust constraints.

### Part 2: nonlinear MPC formulation

Part 2 combines RK4 prediction, online parameter estimation, and constraint penalties. The formulation below describes the Optimization Toolbox implementation, which solves the nonlinear MPC problem using the SQP algorithm in `fmincon`. The MPC Toolbox implementation follows the same overall design, with the differences described afterward.

At each sample, the decision variable $U=[u_0,\ldots,u_{N-1}]$ contains the future four-rotor input vectors. For a prediction horizon of $N$ steps and sampling period $T_s$, the controller solves

$$
\begin{aligned}
U^\star = \arg\min_U \quad&
J_{\mathrm{state}}+J_{\mathrm{soft}}+J_{\mathrm{initial}}+J_{\mathrm{hold}}\\
\text{subject to}\quad&
x_0=y,\qquad
x_{i+1}=F_{\mathrm{RK4}}(x_i,u_i;\hat{\vartheta},T_s),\\
&0\le u_i\le1,\qquad c_{\mathrm{box}}(x_{i+1})\le0,
\quad i=0,\ldots,N-1.
\end{aligned}
$$

Here $x_i\in\mathbb R^{12}$ is a predicted state, $y$ is the current measured state, $\hat{\vartheta}$ contains the estimated physical parameters, and $c_{\mathrm{box}}\le0$ describes the outer box boundaries. The prediction map $F_{\mathrm{RK4}}$ advances the state by one sampling period using RK4 ([Part 1 report, Section II](docs/reports/part1.pdf)).

The four cost components are described in [Part 2, Section IV](docs/reports/part2.pdf):

- **State tracking:** quadratic state-error and terminal-error contributions are aggregated using squared 2-norms, with greater terminal emphasis on position and velocity.
- **Soft constraints:** weighted penalties apply to positive violations of tightened box, height, elliptical obstacle, and integrated thrust limits. The thrust budget accounts for recorded and predicted input deviations from hover; obstacle constraints allow travel around or above each cylinder.
- **Initial trajectory checks:** RK4 predictions at a finer time resolution near the start of the horizon check for constraint violations between the regular prediction points. Penalties on these intermediate violations, together with the tightening margins, reduce collision risk.
- **Target holding:** an additional position-error penalty is activated when the measured position is inside the target cube, encouraging continued residence.

The Optimization Toolbox implementation combines soft penalties for box, height, obstacle, and thrust violations with hard rotor-input bounds and hard outer-box constraints. The detailed spatial constraints, tightening bounds, and thrust-budget formulation are given in [Part 2, Section III](docs/reports/part2.pdf).

Full information parameter estimation fits RK4 predictions to the complete measured input/state history. Estimates are bounded within the prescribed uncertainty range, normalized, and held fixed during each control optimization ([Part 2 report, Section VI](docs/reports/part2.pdf)).

The MPC Toolbox implementation was tuned separately during the coursework, with a shorter prediction horizon, different constraint-tightening margins, and fewer active cost terms. It omits the target-holding cost ($J_{\mathrm{hold}}=0$) and uses soft box/height penalties without the hard outer-box constraints shown above. Near the start of the horizon, its checks at a finer time resolution cover elliptical obstacles only, omitting the corresponding box/height penalties. Its parameter estimation has no explicit bounds.

The explicit Optimization Toolbox formulation handled the more constrained test courses more successfully. These results reflect the implementations and tuning developed during the coursework.

Both implementations apply only the first optimized input vector and warm start the next solve from the previous solution. The input sequence is shifted by one step, repeating its final input to maintain the horizon length ([Part 2 report, Section VII](docs/reports/part2.pdf)).

## Requirements

- MATLAB; the numerical model functions were generated with R2024b.
- Optimization Toolbox for all controllers.
- Model Predictive Control Toolbox and Control System Toolbox for the `mpc` controllers ([MathWorks requirements](https://www.mathworks.com/support/requirements/model-predictive-control-toolbox.html)).
- The included `Core/Model/UAV_nl_model.p`, `UAV_NominalParameters.mat`, and `Core/HelperFunctions/analyzeCourse.p` for the supplied nonlinear plant and coursework analysis.

Symbolic Math Toolbox is only needed to rerun the optional dynamics derivation. The quadrotor simulations do not require Simulink. The physical crane task and controller mathematics are described in [crane/README.md](crane/README.md).

## Run the quadrotor simulations

Open this repository as MATLAB's current folder and choose a controller to run:

```matlab
% Part 1: flight inside a box.
p1mpc = runCoursework(1, 'mpc');
p1opt = runCoursework(1, 'optimization');
p1fixed = runCoursework(1, 'optimization-fixed');

% Part 2: obstacles and uncertain plant parameters.
p2mpc = runCoursework(2, 'mpc');
p2opt = runCoursework(2, 'optimization');
```

Each run displays trajectory and constraint plots, prints an assessment summary, and returns a results struct. It also saves `results.mat` in a new folder under `results/`. Saved data includes the course, controller settings, trajectories, rotor inputs, and computation times.

### Default courses and settings

Course geometry is defined in [Core/defaultCourse.m](Core/defaultCourse.m). Sampling times and prediction horizons are set in the controller files.

| Setting | Part 1 | Part 2 |
| --- | --- | --- |
| Start | `[0.05, 0.05, -0.1]` | `[0.05, 0.05, -0.05]` |
| Target | `[0.5, 0.5, -0.7]` | `[0.45, 0.05, -0.30]` |
| Box lower z boundary | `-0.8` | `-0.4` |
| Elliptical cylinders | 0 | 4 |
| `Tt` / `Te` | 3.3 s / 2.7 s | 5 s / 1 s |
| Target tolerance `eps_t` | 0.02 m | 0.02 m |
| Thrust budget `ThetaMax` | 0.15 | 0.2 |
| Controller sampling time | 0.14 s | 0.14 s |
| MPC Toolbox horizon (steps) | 10 | 7 |
| Optimization Toolbox horizon (steps) | 10 (Euler); 20 (RK4) | 15 |

Part 1 uses nominal plant parameters. Part 2 applies repeatable plant parameter perturbations within the coursework's **±10%** uncertainty bounds. Both controllers initialize their parameter estimates at the nominal values, then update them from the measured input/state history.

### Part 2 ellipse sets

Select an obstacle set with `EllipseSet` when starting a run. The box, start and target points, timing, and parameter perturbations stay the same across sets. The observed outcomes from testing were:

| `EllipseSet` | Obstacles | Observed behaviour |
| --- | --- | --- |
| `default` | 4 | Both implementations complete the course. |
| `five` | 5 | Optimization Toolbox completes the course; MPC Toolbox fails. |
| `six` | 6 | Optimization Toolbox reaches the target but violates an elliptical constraint. |
| `curved` | 2 | Both implementations complete a narrow curved path. |
| `snake` | 4 | Optimization Toolbox completes without violations. MPC Toolbox reaches the target but leaves the box, violating multiple constraints. |

```matlab
curvedRun = runCoursework(2, 'mpc', 'EllipseSet', 'curved');
snakeRun = runCoursework(2, 'optimization', 'EllipseSet', 'snake');
```

### Optional settings

```matlab
% Run without analysis plots.
r = runCoursework(2, 'optimization', 'ShowPlots', false);

% Run Part 2 with a nominal plant for comparison.
nominalRun = runCoursework(2, 'optimization', 'PerturbParameters', false);
```

The `Course` option accepts a custom course struct instead of a named ellipse set.

Course completion was assessed separately by the coursework's automated pass/fail grader. The local runner records computation time without enforcing the assessment's 90-second limit.

## Known limitations

- **Part 2 MPC controller:** gravity is inserted twice in the soft-constraint parameter vector, causing an incorrect hover-thrust penalty calculation.
- **Part 2 tracking cost:** an unintended norm mismatch makes the MPC Toolbox version use a squared Frobenius norm for its quadratic error matrix, while the Optimization Toolbox version uses a squared spectral norm. This may alter the relative weighting of tracking errors, while retaining the same overall MPC formulation.
- **Target timing:** arrival by `Tt` and residence at the target for `Te` are not explicitly enforced as hard constraints. The [Part 1 report, Section VI](docs/reports/part1.pdf), identifies enforcing the arrival deadline as a future improvement.
- **Solver checks:** the controllers apply the returned control input without explicitly checking whether the optimization succeeded.

## Repository layout

Start with `runCoursework.m` to run a quadrotor simulation, or the controller files to inspect the MPC formulations. Key files and folders:

```text
.
├── runCoursework.m                                # MATLAB entry point: select a controller and simulate
├── controllers/                                   # Quadrotor nonlinear MPC implementations
│   ├── part1/                                     # Nominal model with box and thrust limits
│   │   ├── mpc_toolbox.m                          # nlmpc; RK4 predictions and hard constraints
│   │   ├── optimization_toolbox.m                 # Submitted: Euler predictions, input bounds only
│   │   └── optimization_toolbox_fixed.m           # Follow-up: RK4 predictions and hard constraints
│   └── part2/                                     # Obstacles and online parameter estimation
│       ├── mpc_toolbox.m                          # nlmpc; estimation and soft constraints
│       └── optimization_toolbox.m                 # fmincon; bounded estimation, soft penalties and hard box limits
├── Core/                                          # Shared quadrotor simulation support
│   ├── defaultCourse.m                            # Course geometry, obstacles, targets, and limits
│   ├── Model/                                     # Dynamics, parameters, and symbolic derivation
│   │   ├── QuadrotorStateFcnBase.m                # Nominal dynamics for controller predictions
│   │   ├── QuadrotorStateEquationsDerivation.mlx  # Symbolic derivation of the equations of motion
│   │   └── QuadrotorStateEquationsDerivation.pdf  # Dynamics derivation readable without MATLAB
│   └── HelperFunctions/                           # Controller extraction, plotting, and assessment
├── crane/                                         # Physical gantry crane coursework
│   ├── README.md                                  # Task, hardware, control mathematics, and outcome
│   ├── deployment/                                # Hardware controllers and lab framework
│   ├── virtual/                                   # Virtual lab and nonlinear crane simulation
│   ├── examples/                                  # Linear MPC exercises and Simscape models
│   └── docs/                                      # Lab handout and crane model derivation
├── docs/
│   ├── CW_description.pdf                         # Quadrotor assignment brief, readable without MATLAB
│   ├── CW_description.mlx                         # Quadrotor assignment brief
│   ├── images/                                    # Part 2 trajectory and system response figures
│   └── reports/
│       ├── part1.pdf                              # Prediction, constraints, and implementation choices
│       └── part2.pdf                              # Estimation, obstacle avoidance, and computation time
└── results/                                       # Generated trajectories and timings (ignored by Git)
```
