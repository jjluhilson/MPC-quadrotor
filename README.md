# Predictive control coursework: quadrotor and gantry crane

MATLAB coursework implementing nonlinear model predictive control for a quadrotor moving from a start point to a target inside a constrained flight region. Part 1 considers a rotated rectangular box and nominal plant parameters. Part 2 adds elliptical cylinder obstacles and uncertain plant parameters.

The coursework also included **physical deployment on a small-scale gantry crane carrying a suspended metal ball**. The [crane summary](crane/README.md) describes the task and control formulation; the deployment code, lab framework, and supporting exercises are in `crane/`.

The controller must keep four normalized rotor inputs in `[0, 1]`, respect an integrated thrust budget above hover, reach the target cube by `Tt`, and remain there for `Te`. It receives 12 measured states describing position, orientation, linear velocity, and angular velocity. The coordinate convention uses **negative z for height above the ground**.

The [Part 1 report](docs/reports/part1.pdf) and [Part 2 report](docs/reports/part2.pdf) discuss Euler and RK4 prediction methods alongside the MPC formulations and implementation choices. Part 1 covers nominal flight with box and thrust limits. Part 2 extends the formulation to obstacle avoidance and uncertain plant parameters, including more complex constraints, online parameter estimation, and the resulting optimization requirements. The assignment brief is in [CW_description.mlx](docs/CW_description.mlx).

## Controllers

The Model Predictive Control Toolbox and Optimization Toolbox approaches are intended to be equivalent implementations of the same nonlinear MPC problem. Both predict the quadrotor's motion, optimize a future sequence of rotor inputs, apply the first input, and repeat at the next sample. The difference is how the problem is implemented in MATLAB:

- **MPC Toolbox:** define the prediction model, cost, and constraints through `nlmpc` callbacks, then calculate each move with `nlmpcmove`.
- **Optimization Toolbox:** assemble the input sequence, state predictions, cost, and constraints explicitly, then solve with `fmincon`.

The implementations differ in constraint handling, prediction methods, and tuning, as detailed below. They therefore do not all solve identical numerical problems in their current form.

| Part | MPC implementation | Main features |
| --- | --- | --- |
| 1 | [MPC Toolbox](controllers/part1/mpc_toolbox.m) | RK4 predictions; hard box and thrust constraints. |
| 1 | [Optimization Toolbox: Euler](controllers/part1/optimization_toolbox.m) | Rotor-input bounds active; box and thrust inequalities disabled. |
| 1 | [Optimization Toolbox: RK4](controllers/part1/optimization_toolbox_fixed.m) | Hard box and thrust constraints; warm starts. |
| 2 | [MPC Toolbox](controllers/part2/mpc_toolbox.m) | Parameter estimation; soft box, obstacle, and thrust constraints. |
| 2 | [Optimization Toolbox](controllers/part2/optimization_toolbox.m) | Bounded parameter estimation; hard box constraints; obstacle and thrust penalties. |

Each controller file contains `mySetup(shape)`, `myMPController(param, y)`, and its helper functions. `runCoursework` extracts these into a separate directory for each simulation.

## Control approach

Part 1 uses the nominal dynamics in `Core/Model/QuadrotorStateFcnBase.m`. Part 2 includes parameterized dynamics and estimates eight physical parameters from the complete input/state history. The hover input is `m*g/(4*k*omegaMax2)` per rotor (approximately 0.4730 nominally).

### Part 1: prediction and constraint handling

The [Part 1 report, Sections VI–VII](docs/reports/part1.pdf), explains the practical differences from the intended formulation. Enabling the Optimization Toolbox implementation's box and thrust inequalities caused it to fail, so they were left inactive. The code defines these constraints but does not pass them to `fmincon`; only the rotor-input bounds are enforced. With those inequalities inactive, RK4 reached the goal faster but produced more constraint violations than Euler, so this version retained Euler predictions. It also starts each solve from hover inputs because reusing the previous solution had hurt performance during development.

The MPC Toolbox implementation uses RK4 with active hard box and thrust constraints. The separate `optimization-fixed` variant also enables those nonlinear constraints and uses RK4, together with a shifted previous solution as the initial guess. Its prediction horizon is longer, as listed in the simulation settings below.

### Part 2: estimation, soft constraints, and warm starts

The [Part 2 report, Sections II–VII](docs/reports/part2.pdf), develops the shared MPC design using RK4 predictions, full information parameter estimation, and penalties for constraint violations. Both implementations warm start subsequent solves from the previous solution. The report describes shifting the input sequence by one step and repeating the final input; the MPC Toolbox interface also takes a predicted state trajectory, whereas the direct optimization code recomputes states from the candidate inputs.

The tracking objective sums the squared 2-norms of quadratic state-error and terminal-error contributions.

The report combines soft constraint penalties with hard box boundaries. The Optimization Toolbox code implements this using SQP control optimization and bounds its parameter estimates to 90–110% of their nominal values. The MPC Toolbox code leaves the hard box callback disabled and uses unbounded `fminsearch` for estimation. Prediction horizons and penalty tuning also differ between the two implementations.

The Optimization Toolbox controller additionally checks a finer initial trajectory and penalizes leaving the target after arrival. Soft penalties do not guarantee obstacle avoidance or target residence. Section VII of the Part 2 report compares hard and soft constraint formulations, reporting total computation times of 740 s and 23 s respectively.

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

### Inspect the results

For example, after running the Part 2 Optimization Toolbox controller: # TODO: necessary?

```matlab
p2opt.summary
position = p2opt.states(:,1:3);    % Position [x y z] in metres
totalControllerTime = p2opt.compTime.setup + sum(p2opt.compTime.MPC); % Seconds
saved = load(fullfile(p2opt.outputDirectory, 'results.mat'));
```

The first 12 columns of `states` contain `[x y z phi theta psi vx vy vz p q r]`, with one row per entry in `time`.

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

Part 1 uses nominal plant parameters. Part 2 applies repeatable plant parameter perturbations within **±5%**, while the controllers start with nominal values. The assignment permits ±10% uncertainty. # TODO: double check 5 or 10%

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
│   │   ├── optimization_toolbox.m                 # fmincon; Euler predictions, input bounds only
│   │   └── optimization_toolbox_fixed.m           # fmincon; RK4 predictions and hard constraints
│   └── part2/                                     # Obstacles and online parameter estimation
│       ├── mpc_toolbox.m                          # nlmpc; estimation and soft constraints
│       └── optimization_toolbox.m                 # fmincon; bounded estimation and hard box bounds
├── Core/                                          # Shared quadrotor simulation support
│   ├── defaultCourse.m                            # Course geometry, obstacles, targets, and limits
│   ├── Model/                                     # Dynamics, parameters, and symbolic derivation
│   │   ├── QuadrotorStateFcnBase.m                # Nominal dynamics for controller predictions
│   │   └── QuadrotorStateEquationsDerivation.mlx  # Symbolic derivation of the equations of motion
│   └── HelperFunctions/                           # Controller extraction, plotting, and assessment
├── crane/                                         # Physical gantry crane coursework
│   ├── README.md                                  # Task, hardware, control mathematics, and outcome
│   ├── deployment/                                # Hardware controllers and lab framework
│   ├── virtual/                                   # Virtual lab and nonlinear crane simulation
│   ├── examples/                                  # Linear MPC exercises and Simscape models
│   └── docs/                                      # Lab handout and crane model derivation
├── docs/
│   ├── CW_description.mlx                         # Quadrotor assignment brief
│   └── reports/
│       ├── part1.pdf                              # Prediction, constraints, and implementation choices
│       └── part2.pdf                              # Estimation, obstacle avoidance, and computation time
└── results/                                       # Generated trajectories and timings (ignored by Git)
```
