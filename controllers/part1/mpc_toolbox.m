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
    param.horizon = 10;
    param.Tf = shape.Tt + shape.Te;
    param.eps_t = shape.eps_t;
end % End of mySetup
function u = myMPController(param, y)
%% Design your controller here
    persistent u_prev
    persistent time
    if isempty(u_prev)
        u_prev = param.equilibrium_u_vector;
        time = 0;
    end

    % Define system dimensions
    nx = 12; % Number of states
    nu = 4; % Number of control inputs

    % Create nonlinear MPC object
    nlobj = nlmpc(nx, nx, nu);

    % Specify sampling time
    nlobj.Ts = param.Ts;

    % Define prediction and control horizons
    nlobj.PredictionHorizon = param.horizon;  % Prediction horizon
    nlobj.ControlHorizon = param.horizon;     % Control horizon


    % Define constraints (if any)
    for i=1:4
        nlobj.ManipulatedVariables(i).Min = 0; % Minimum control input
        nlobj.ManipulatedVariables(i).Max = 1; % Maximum control input
    end

    % Specify the state function (nonlinear dynamics)
    nlobj.Optimization.CustomIneqConFcn = @(X,U,e,data) ineqConstraints(X,U,e,data, time, param.Tf, param.horizon, u_prev, param.maxThrust, param.equilibrium_u, param.Ts, param.box.bot, param.box.h, 0.0005);
    nlobj.Model.StateFcn = @(x, u) predictState(x, u, param.Ts);
    nlobj.Model.IsContinuousTime = false;
    nlobj.Model.OutputFcn = @(x,u) getOutput(x,u);

    % Define cost function (minimize deviation from target state)
    nlobj.Optimization.CustomCostFcn = @(X, U, e, data) custom_cost_function(X, U, data);


    % Validate the nonlinear MPC object
    x0 = [param.start'; zeros(9,1)]; % Initial state
    u0 = param.equilibrium_u_vector;      % Initial control input

    validateFcns(nlobj, x0, u0);
    % Compute control input
    u = nlmpcmove(nlobj, y, u_prev(:,end), [param.target zeros(1,9)]);
    u = min(1, max(0, u)); % weird error where I got -0
 
    u_prev = [u_prev u];
    time = time + param.Ts;

end % End of myMPController

function nextState = predictState(x,u,Ts)
%     f = QuadrotorStateFcnBase(x,u);
%     nextState = x + Ts*f;
%     [A,B] = QuadrotorStateJacobianFcnBase(x,u);

    % RK4
    k1 = QuadrotorStateFcnBase(x, u);
    k2 = QuadrotorStateFcnBase(x + (Ts/2)*k1, u);  % Assuming u is constant over Ts
    k3 = QuadrotorStateFcnBase(x + (Ts/2)*k2, u);
    k4 = QuadrotorStateFcnBase(x + Ts*k3, u);
    
    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);

end

function output = getOutput(x,u)
    output = x;
end

function cost = custom_cost_function(X, U, data)
    % Calculate the state error
    state_error = X(2:end,:) - data.References;

    % Define weights for the states (adjust these as needed)
    weights = [30 30 30 1 1 1 1 1 1 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error * diag(weights) * state_error'; % Element-wise multiplication

    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error(1:end), 2)^2;
    % Total cost
    cost = state_cost;
end

function cineq = ineqConstraints(X,U,e,data, time, Tf, horizon_length, previous_u, maxThrust, equilibrium_u, Ts, rect, height, error_margin)
    iterations_left = min(ceil((Tf - time)/Ts),horizon_length);
    previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u,[1, 2]);
    cumulative_sum = sum(U(1:iterations_left,:) - ones(size(U(1:iterations_left,:))).*equilibrium_u, [1, 2]); % Sum of inputs over the horizon
    cThrust = (previous_sum + cumulative_sum)*Ts - maxThrust;

    
    [cross1,cross2,cross3,cross4] = crossProducts(X(:,1), X(:,2), rect, error_margin);

    Z = X(:,3);
    ZNeg = -Z + height;
    cineq = [cThrust;cross1;cross2;cross3;cross4;Z;ZNeg];
end

function [cross1,cross2,cross3,cross4] = crossProducts(X,Y,rect, eps_t)
    x1 = rect(1,1);
    y1 = rect(1,2);
    x2 = rect(2,1);
    y2 = rect(2,2);
    x3 = rect(3,1);
    y3 = rect(3,2);
    x4 = rect(4,1);
    y4 = rect(4,2);
    cross1 = (x2 - x1)*(Y - y1) - (y2 - y1)*(X - x1) + eps_t;
    cross2 = (x3 - x2)*(Y - y2) - (y3 - y2)*(X - x2) + eps_t;
    cross3 = (x4 - x3)*(Y - y3) - (y4 - y3)*(X - x3) + eps_t;
    cross4 = (x1 - x4)*(Y - y4) - (y1 - y4)*(X - x4) + eps_t;
end
