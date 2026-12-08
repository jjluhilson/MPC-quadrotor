function param = mySetup(shape)
%% Modify the following function for your setup function
    load('UAV_NominalParameters.mat');
    param.Ts = 0.14;     % This is a sample way to set your sampling time
    param.k = kVal;
    param.m = mVal;
    param.omegaMaxSquared = omegaMax2Val;
    param.start = shape.start;
    param.target = shape.target;
    param.equilibrium_u = param.m * 9.81 / (4 * param.k * param.omegaMaxSquared);
    param.equilibrium_u_vector = ones(4,1) .* param.equilibrium_u;
    param.N = ceil((shape.Tt + shape.Te)/param.Ts);
    param.maxThrust = shape.ThetaMax;
    param.box = shape.constraints.rect;
    param.horizon = 20;
    param.Tf = shape.Tt + shape.Te;
    param.eps_t = shape.eps_t;
end % End of mySetup

function u = myMPController(param, y)
    persistent u_prev
    persistent time
    persistent Uopt_prev
    if isempty(u_prev)
        u_prev = param.equilibrium_u_vector;
        Uopt_prev = repmat(param.equilibrium_u_vector, param.horizon, 1);
        time = 0;
    end

    % Define system dimensions
    nu = 4;  % Number of control inputs

    % Define the cost function
    costFunction = @(U) custom_cost_function(U, y, [param.target'; zeros(9,1)], param.Ts, param.horizon);

    % Define the nonlinear constraints
    nonlcon = @(U) ineqConstraints(U, y, time, param.Tf, param.horizon, u_prev, param.maxThrust, param.equilibrium_u, param.Ts, param.box.bot, param.box.h, 0);

    % Define bounds for control inputs
    lb = zeros(nu * param.horizon, 1);
    ub = ones(nu * param.horizon, 1);
    % Initial guess for control inputs
    % U0 = repmat(param.equilibrium_u_vector, param.horizon, 1);
    % Uopt_prev
    % Solve the optimization problem
    % options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp', 'MaxIterations', 1000);
    options = optimoptions('fmincon', 'Algorithm', 'sqp', 'MaxIterations', 1000, 'MaxFunctionEvaluations', 10000);
    % U_opt = fmincon(costFunction, U0, [], [], [], [], lb, ub, [], options);
    % U_opt = fmincon(costFunction, U0, [], [], [], [], lb, ub, nonlcon);
    % options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');
    U_opt = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, nonlcon, options);
    % U_opt = fmincon(costFunction, U0, [], [], [], [], lb, ub, nonlcon, options);
    % U_opt = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub);
    % U_opt = fmincon(costFunction, U0, [], [], [], [], lb, ub);
    % disp("NEXT ONE");
    % Extract the first control input
    u = U_opt(1:nu);

    % reshape(U_opt, [], param.horizon)

    % Clip control inputs to [0, 1] to avoid numerical issues
    u = min(1, max(0, u));

    % Update persistent variables
    u_prev = [u_prev; u];
    % Uopt_prev = [U_opt(nu+1:end);param.equilibrium_u_vector];
    Uopt_prev = [U_opt(nu+1:end);U_opt(end-nu+1:end)];
    time = time + param.Ts;
end

function cost = custom_cost_function(U, x0, target, Ts, horizon)
    % Reshape U into a matrix of control inputs
    U = reshape(U, [], horizon);

    % Simulate the system over the horizon
    X = zeros(12, horizon+1);
    X(:,1) = x0;
    for k = 1:horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), Ts);
    end
    % X
    % Calculate the state error
    state_error = X(:,2:end) - target;

    % Define weights for the states (adjust these as needed)
    weights = [30 30 30 1 1 1 1 1 1 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error' * diag(weights) * state_error;

    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error(1:end), 2)^2;

    % Total cost
    cost = state_cost;
end

function [c,ceq] = ineqConstraints(U, x0, time, Tf, horizon_length, previous_u, maxThrust, equilibrium_u, Ts, rect, height, error_margin)
    % Reshape U into a matrix of control inputs
    U = reshape(U, [], horizon_length);

    % Calculate the cumulative thrust constraint
    iterations_left = min(ceil((Tf - time)/Ts), horizon_length);
    previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    cumulative_sum = sum(U(:,1:iterations_left) - ones(size(U(:,1:iterations_left))).*equilibrium_u, 'all');
    cThrust = (previous_sum + cumulative_sum) * Ts - maxThrust;

    % Simulate the system over the horizon
    X = zeros(12, horizon_length);
    X(:,1) = x0;
    for k = 1:horizon_length-1
        X(:,k+1) = predictState(X(:,k), U(:,k), Ts);
    end

    % disp("X from ineq");
    % X

    % Calculate the cross product constraints
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), rect, error_margin);

    % Calculate the height constraints
    Z = X(3,:) + 0.024;
    ZNeg = -Z + height + 0.04;

    % Combine all constraints
    c = [cThrust cross1 cross2 cross3 cross4 Z ZNeg];
    % c = [cross1 cross2 cross3 cross4];
    % c = [cross1];
    % c = -1;
    ceq = 0;
end

function nextState = predictState(x, u, Ts)
    % RK4 integration
    k1 = QuadrotorStateFcnBase(x, u);
    k2 = QuadrotorStateFcnBase(x + (Ts/2)*k1, u);
    k3 = QuadrotorStateFcnBase(x + (Ts/2)*k2, u);
    k4 = QuadrotorStateFcnBase(x + Ts*k3, u);
    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
    % f = QuadrotorStateFcnBase(x, u);
    % nextState = x + f*Ts;
end

function [cross1, cross2, cross3, cross4] = crossProducts(X, Y, rect, error_margin)
    x1 = rect(1,1);
    y1 = rect(1,2);
    x2 = rect(2,1);
    y2 = rect(2,2);
    x3 = rect(3,1);
    y3 = rect(3,2);
    x4 = rect(4,1);
    y4 = rect(4,2);
    cross1 = (x2 - x1)*(Y - y1) - (y2 - y1)*(X - x1) + error_margin;
    cross2 = (x3 - x2)*(Y - y2) - (y3 - y2)*(X - x2) + error_margin;
    cross3 = (x4 - x3)*(Y - y3) - (y4 - y3)*(X - x3) + error_margin;
    cross4 = (x1 - x4)*(Y - y4) - (y1 - y4)*(X - x4) + error_margin;
end