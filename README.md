# Predictive control coursework: quadrotor and gantry crane

MATLAB coursework implementing nonlinear model predictive control for a quadrotor moving from a start point to a target inside a constrained flight region. Part 1 considers a rotated rectangular box and nominal plant parameters. Part 2 adds elliptical cylinder obstacles and uncertain plant parameters.

The coursework also included **physical deployment on a small-scale gantry crane carrying a suspended metal ball**. The [crane summary](crane/README.md) describes the task and control formulation; the deployment code, lab framework, and supporting exercises are in `crane/`.

The controller must keep four normalized rotor inputs in `[0, 1]`, respect an integrated thrust budget above hover, reach the target cube by `Tt`, and remain there for `Te`. It receives 12 measured states describing position, orientation, linear velocity, and angular velocity. The coordinate convention uses **negative z for height above the ground**.

The [Part 1 report](docs/reports/part1.pdf) and [Part 2 report](docs/reports/part2.pdf) discuss the design and coursework results. The assignment brief is in [CW_description.mlx](docs/CW_description.mlx).

## Controllers

Each part compares nonlinear MPC using the Model Predictive Control Toolbox with a direct optimization approach using the Optimization Toolbox. Part 1 includes an Euler baseline and a constrained RK4 optimization controller. Part 2 adds parameter estimation and obstacle avoidance.

| Part | Controller | Main features |
| --- | --- | --- |
| 1 | [MPC Toolbox](controllers/part1/mpc_toolbox.m) | RK4 predictions; hard box and thrust constraints. |
| 1 | [Optimization baseline](controllers/part1/optimization_toolbox.m) | Euler predictions; rotor-input bounds only. |
| 1 | [Constrained optimization](controllers/part1/optimization_toolbox_fixed.m) | RK4 predictions; hard box and thrust constraints; warm starts. |
| 2 | [MPC Toolbox](controllers/part2/mpc_toolbox.m) | Parameter estimation; soft box, obstacle, and thrust constraints. |
| 2 | [Optimization Toolbox](controllers/part2/optimization_toolbox.m) | Bounded parameter estimation; hard box constraints; obstacle and thrust penalties. |

Each controller file contains `mySetup(shape)`, `myMPController(param, y)`, and its helper functions. `runCoursework` extracts these into a separate directory for each simulation.

## Control approach

Both approaches predict nonlinear motion and repeatedly apply the first optimized rotor-input vector. Part 1 uses the nominal dynamics in `Core/Model/QuadrotorStateFcnBase.m`. Part 2 includes parameterized dynamics and estimates eight physical parameters from the complete input/state history. The hover input is `m*g/(4*k*omegaMax2)` per rotor (approximately 0.4730 nominally).

The Part 2 optimization controller uses bounded `fmincon` estimation over 90–110% of each nominal parameter, RK4 predictions, SQP control optimization, and a shifted input warm start. Box and height constraints are hard inequalities; thrust and obstacle violations are penalized in the cost. Additional penalties check a finer initial trajectory and discourage leaving the target after arrival. These penalties do not guarantee obstacle avoidance or target residence.

## Requirements

- MATLAB; the numerical model functions were generated with R2024b.
- Optimization Toolbox for the `optimization` and `optimization-fixed` approaches.
- Model Predictive Control Toolbox and Control System Toolbox for the `mpc` approaches. Their default nonlinear solver also requires Optimization Toolbox. See the [MathWorks product requirements](https://www.mathworks.com/support/requirements/model-predictive-control-toolbox.html).
- The included `Core/Model/UAV_nl_model.p`, `UAV_NominalParameters.mat`, and `Core/HelperFunctions/analyzeCourse.p` for the supplied nonlinear plant and coursework analysis.

Simulink is not used by the quadrotor simulation workflow. Symbolic Math Toolbox is only needed to rerun the optional dynamics derivation, not to evaluate the already generated numerical functions. The physical crane task and controller mathematics are described in [crane/README.md](crane/README.md).

## Run the quadrotor simulations

Open this repository as MATLAB's current folder. Add only the root if calling from elsewhere; the runner manages its own paths. Avoid `addpath(genpath(...))`, which can expose competing controller and helper functions.

```matlab
% Part 1: flight inside a box.
p1mpc = runCoursework(1, 'mpc');
p1opt = runCoursework(1, 'optimization');
p1fixed = runCoursework(1, 'optimization-fixed');

% Part 2: obstacles and uncertain plant parameters.
p2mpc = runCoursework(2, 'mpc');
p2opt = runCoursework(2, 'optimization');
```

Each call creates a unique directory under `results/partN-approach/` containing:

- `controller_source.m`: a snapshot of the selected combined source.
- `functions/`: the individual functions produced by `extractFunctions`.
- `results.mat`: a `results` struct with the course, controller settings, actual plant parameters, MATLAB/toolbox versions, time, states, requested and saturated inputs, setup/controller computation times, and analysis text.

The coursework analysis helper prints the assessment summary and displays trajectory/constraint plots. Raw trajectories are saved before analysis, so they remain available if the protected analysis helper fails. Existing run directories are not overwritten. The runner clears extracted persistent controller state and restores the caller's working directory, MATLAB path, and random-number-generator state when it finishes or errors.

```matlab
% Suppress analysis plots; optimization solvers may still print diagnostics.
r = runCoursework(2, 'optimization', 'ShowPlots', false);

% Inspect or reload the output.
r.summary
sum(r.compTime.MPC) + r.compTime.setup
position = r.states(:,1:3);    % Position [x y z]
saved = load(fullfile(r.outputDirectory, 'results.mat'));
```

The controller state is `[x y z phi theta psi vx vy vz p q r]`, stored in `r.states(:,1:12)`. `time` and `states` include the initial sample. `inputs` and `appliedInputs` have one fewer row and describe the input applied over each interval ending at `time(2:end)`. Controller computation times have one entry per controller call.

### Course and simulation settings

The development courses in [Core/defaultCourse.m](Core/defaultCourse.m) use the following geometry and settings:

| Setting | Part 1 | Part 2 |
| --- | --- | --- |
| Start | `[0.05, 0.05, -0.1]` | `[0.05, 0.05, -0.05]` |
| Target | `[0.5, 0.5, -0.7]` | `[0.45, 0.05, -0.30]` |
| Box lower z boundary | `-0.8` | `-0.4` |
| Elliptical cylinders | 0 | 5 |
| `Tt` / `Te` | 3.3 s / 2.7 s | 5 s / 1 s |
| Target tolerance `eps_t` | 0.02 m | 0.02 m |
| Thrust budget `ThetaMax` | 0.15 | 0.2 |
| Controller sampling time | 0.14 s | 0.14 s |
| Prediction horizon | MPC: 10; Euler baseline: 10; constrained RK4: 20 | MPC: 7; optimization: 15 |

By default, the runner uses **nominal plant parameters for Part 1** and deterministic perturbations for Part 2. The course generator uses `rng(15012)` and `(rand()-0.5)*0.1+1`, giving factors within **±5%**, although the assignment allows ±10%. The controller receives nominal parameters; only the simulated plant receives the perturbations.

```matlab
% Test Part 1 with plant parameter uncertainty.
r = runCoursework(1, 'mpc', 'PerturbParameters', true);

% Run Part 2 with a nominal plant for comparison.
r = runCoursework(2, 'optimization', 'PerturbParameters', false);

% Test a Part 2 course with one obstacle.
customCourse = r.course;
customCourse.shape.constraints.ellipses = customCourse.shape.constraints.ellipses(1);
r = runCoursework(2, 'optimization', 'Course', customCourse);
```

The plant is integrated using `ode23t`, a 0.001 s output grid and maximum integration step, and relative tolerance `1e-3`. The simulation loop runs at `0:Ts:(Tt+Te)` and integrates a complete interval after the last call. With the 6 s courses and `Ts = 0.14`, the last recorded time is 6.02 s. The runner reports computation times but does not impose the assessment's 90 s timeout.

## Known limitations

- **Part 1 optimization baseline:** only rotor-input bounds are passed to `fmincon`; box and thrust constraints are inactive. It uses Euler predictions and starts from hover at every call. The `optimization-fixed` controller enables the nonlinear constraints, uses RK4, and warm starts from the preceding solution.
- **Part 2 MPC controller:** its custom hard-constraint callback is disabled. Parameter estimation uses unbounded `fminsearch` and starts only when the input history has more than four columns. Gravity is inserted twice in the soft-constraint parameter vector, causing an incorrect hover-thrust penalty calculation.
- **Objective terminology:** although the reports describe quadratic tracking costs, the code squares norms of weighted error Gram matrices/scalars. This produces higher-order error penalties rather than the usual sum of stage-wise quadratic errors.
- The controllers do not explicitly impose the full target-arrival/residence requirement as hard constraints. Solver exit status is not consistently checked before applying a move. Simulation completion alone does not establish successful course completion.

The linked reports document the coursework results. Numerical performance, report timings, and compatibility with other MATLAB releases have not been independently revalidated.

## Repository layout

```text
.
├── README.md
├── runCoursework.m
├── controllers/
│   ├── part1/
│   └── part2/
├── Core/
│   ├── defaultCourse.m
│   ├── Model/
│   └── HelperFunctions/
├── crane/
├── docs/
│   ├── CW_description.mlx
│   └── reports/
└── results/                    # Generated files, ignored by Git
```
