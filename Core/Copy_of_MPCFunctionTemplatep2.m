function param = mySetup(shape)
    %% Modify the following function for your setup function
    load('UAV_NominalParameters.mat');
    param.Ts = 0.14;     % This is a sample way to set your sampling time

    param.IxxVal = IxxVal;
    param.IyyVal = IyyVal;
    param.IzzVal = IzzVal;
    param.kVal = kVal;
    param.lVal = lVal;
    param.mVal = mVal;
    param.bVal = bVal;
    param.gVal = 9.81;
    param.omegaMax2Val = omegaMax2Val;

    param.nominalValues = [param.IxxVal; param.IyyVal; param.IzzVal; param.kVal; param.lVal; param.mVal; param.bVal; param.omegaMax2Val];
    
    param.start = shape.start;
    param.target = shape.target;
    param.equilibrium_u = param.mVal * param.gVal / (4 * param.kVal * param.omegaMax2Val);
    param.equilibrium_u_vector = ones(4,1) .* param.equilibrium_u;
    param.N = ceil((shape.Tt + shape.Te)/param.Ts);
    param.maxThrust = shape.ThetaMax;
    param.box = shape.constraints.rect;
    param.horizon = 15;
    param.Tf = shape.Tt + shape.Te;
    param.eps_t = shape.eps_t;
    param.ellipses = shape.constraints.ellipses; % max of 10

end % End of mySetup

function u = myMPController(param, y)
%% Design your controller here
    persistent u_prev
    persistent time
    persistent paramEstimates
    persistent prevStates
    persistent Uopt_prev
    persistent Xopt_prev
    if isempty(u_prev)
        u_prev = param.equilibrium_u_vector;
        % u_prev = zeros(size(param.equilibrium_u_vector));
        time = 0;
        paramEstimates = param.nominalValues;
        prevStates = y;
        Uopt_prev = param.equilibrium_u_vector';
        Xopt_prev = y';
    else
        prevStates = [prevStates y];
    end


    % %% Estimation problem
    % % t1 = toc;
    if (size(u_prev,2) > 1)
        nx = 12;
        nu = 8; % number of parameters to estimate

        nlobjestimate = nlmpc(nx, nx, 'MV', [1 2 3 4 5 6 7 8], 'MD', [9 10 11 12]);

        nlobjestimate.Ts = param.Ts;

        % Define prediction and control horizons
        nlobjestimate.PredictionHorizon = size(u_prev, 2) - 1;  % Prediction horizon
        % nlobj.PredictionHorizon = 40;  % Prediction horizon
        nlobjestimate.ControlHorizon = 1;     % Control horizon

        % Set bounds on normalized parameter estimates
        for i=1:nu
            nlobjestimate.ManipulatedVariables(i).Min = 0.9; % Minimum control input
            nlobjestimate.ManipulatedVariables(i).Max = 1.1; % Maximum control input

            nlobjestimate.ManipulatedVariables(i).ScaleFactor = 0.1;
            nlobjestimate.ManipulatedVariables(i).RateMax = 1;
        end

        normalisedParamEstimates = paramEstimates ./ param.nominalValues;

        optionsestimate = nlmpcmoveopt;
        optionsestimate.X0 = prevStates';
        optionsestimate.MV0 = normalisedParamEstimates';

        % prevStates'
        % normalisedParamEstimates'

        % Define cost function (minimize deviation from target state)
        nlobjestimate.Optimization.CustomCostFcn = @(X, U, e, data) estimation_cost_function(X, U, prevStates, param, data, normalisedParamEstimates);
        nlobjestimate.Model.StateFcn = @(x, u) predictStateEstimation(x, u, param); % separate function to predict state over entire estimation horizon
        nlobjestimate.Model.IsContinuousTime = false;
        nlobjestimate.Model.OutputFcn = @(x,u) x;

        % nlobjestimate.Optimization.UseSuboptimalSolution = true;
        nlobjestimate.Optimization.SolverOptions.Algorithm = 'sqp';
        % nlobj.Optimization.SolverOptions.SpecifyConstraintGradient = false;
        % nlobj.Optimization.SolverOptions.SpecifyObjectiveGradient = false;

        % prevStates



        Xtest = zeros(size(prevStates'));
        Xtest(1,:) = prevStates(:,1)';

        for i=1:size(u_prev, 2) - 1
            Xtest(i+1,:) = predictState(Xtest(i,:)',u_prev(:,i+1),param.Ts,[paramEstimates(1:7); param.gVal; paramEstimates(8)])';
        end

        Xtest = zeros(size(prevStates'));
        Xtest(1,:) = prevStates(:,1)';

        for i=1:size(u_prev, 2) - 1
            Xtest(i+1,:) = predictState(Xtest(i,:)',u_prev(:,i+1),param.Ts,[paramEstimates(1:7); param.gVal; paramEstimates(8)])';
        end

        estimated = norm(abs(Xtest' - prevStates), 2)^2;

        if (estimated > 1e-2)
            [u, ~, info] = nlmpcmove(nlobjestimate, prevStates(:,1), normalisedParamEstimates, prevStates(:,end)', u_prev(:,2:end)', optionsestimate);
            u
            paramEstimates = u .* param.nominalValues;

        end
    
        % estimationCostFunction = @(param_estimates) estimation_cost_function_fmincon(prevStates, u_prev, param, param_estimates);
        % % Define bounds for control inputs
        % lbEstimate = ones(size(param.nominalValues)) * 0.9;
        % ubEstimate = ones(size(param.nominalValues)) * 1.1;
        % 
        % % paramEstimates
        % normalisedParamEstimates = paramEstimates ./ param.nominalValues;
        % newNormalisedParamEstimates = fmincon(estimationCostFunction, normalisedParamEstimates, [], [], [], [], lbEstimate, ubEstimate)
        % newParamEstimates = newNormalisedParamEstimates .* param.nominalValues;
        % 0;
        % paramEstimates = newParamEstimates;


    end
    % % t2 = toc;
    % % timediff1 = t2-t1


    %% Control problem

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
    for i=1:nu
        nlobj.ManipulatedVariables(i).Min = 0; % Minimum control input
        nlobj.ManipulatedVariables(i).Max = 1; % Maximum control input
    end

    % Specify the state function (nonlinear dynamics)
    nlobj.Optimization.CustomIneqConFcn = @(X,U,e,data) ineqConstraints(X,U,e,data, time, param.Tf, param.horizon, u_prev, param.maxThrust, param.equilibrium_u, param.Ts, param.box.bot, param.box.h, 0.0005);
    % nlobj.Optimization.CustomIneqConFcn = @(X,U,e,data) ineqConstraints(X,U,e,data, time, param.Tf, param.horizon, u_prev, param.maxThrust, param.equilibrium_u, param.Ts, param.box.bot, param.box.h, 0);
    nlobj.Model.StateFcn = @(x, u) predictState(x, u, param.Ts, [paramEstimates(1:7); param.gVal; paramEstimates(8)]);
    nlobj.Model.IsContinuousTime = false;
    nlobj.Model.OutputFcn = @(x,u) x;
    
    options = nlmpcmoveopt;
    options.X0 = Xopt_prev;
    options.MV0 = Uopt_prev;

    % Define cost function (minimize deviation from target state)
    nlobj.Optimization.CustomCostFcn = @(X, U, e, data) control_cost_function(X, U, data);


    % Validate the nonlinear MPC object
    x0 = [param.start'; zeros(9,1)]; % Initial state
    u0 = param.equilibrium_u_vector;      % Initial control input

    validateFcns(nlobj, x0, u0);
    % Compute control input
    [u, ~, info] = nlmpcmove(nlobj, y, u_prev(:,end), [param.target zeros(1,9)], [], options);
    u = min(1, max(0, u)); % weird error where I got -0
    
    u_prev = [u_prev u];
    Uopt_prev = [info.MVopt(2:end,:); info.MVopt(end,:)];
    Xopt_prev = [info.Xopt(2:end,:); predictState(info.Xopt(end,:)',info.MVopt(end,:)',param.Ts,[paramEstimates(1:7); param.gVal; paramEstimates(8)])'];
    time = time + param.Ts;

    % t3 = toc;
    % timediff2 = t3-t2

end % End of myMPController

function cost = control_cost_function(X, U, data)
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

function cost = estimation_cost_function(states, inputs, reference_states, param, data, normalisedParamEstimates)
    X = states';

    paramEstimates = (inputs(1,1:8)' .* param.nominalValues);
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];
    u = inputs(:,9:end);

    Xtest = zeros(size(states));
    Xtest(1,:) = reference_states(:,1);

    for i=1:size(inputs, 1) - 1
        Xtest(i+1,:) = predictState(Xtest(i,:)',u(i,:)',param.Ts,paramEstimates)';
    end

    estimation_error = abs(Xtest' - reference_states);

    weighted_estimation_error = estimation_error(:,1:end-1)' * eye(size(reference_states,1)) * estimation_error(:,1:end-1);
    % weighted_estimation_error = estimation_error' * eye(size(reference_states,1)) * estimation_error;

    weighted_terminal_error = estimation_error(:,end)' * 50*eye(size(reference_states,1)) * estimation_error(:,end);

    estimation_cost = norm(weighted_estimation_error, 2)^2 + norm(weighted_terminal_error, 2)^2;
    % cost = norm(weighted_estimation_error, 2)^2;

    param_change_error = abs(inputs(1,1:8)' - normalisedParamEstimates);
    param_change_cost = norm(param_change_error, 2)^2;


    cost = 1e4 * estimation_cost + param_change_cost;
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

function nextState = predictState(x, u, Ts, paramEstimates)
    % RK4 integration

    k1 = Derivative(x, u, paramEstimates);
    k2 = Derivative(x + (Ts/2)*k1, u, paramEstimates);
    k3 = Derivative(x + (Ts/2)*k2, u, paramEstimates);
    k4 = Derivative(x + Ts*k3, u, paramEstimates);

    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
end

function nextState = predictStateEstimation(x, inputs, param)
    paramEstimates = inputs(1:8,:);
    u = inputs(9:end,:);

    paramEstimates = paramEstimates .* param.nominalValues;
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % x, u, param.Ts, paramEstimates
    nextState = predictState(x, u, param.Ts, paramEstimates);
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


function out1 = Derivative(in1,in2,in3)
    %DerivativeWParams
    %    OUT1 = DerivativeWParams(IN1,IN2,IN3)
    
    %    This function was generated by the Symbolic Math Toolbox version 24.2.
    %    27-Feb-2025 23:44:16
    
    Ixx = in3(1,:);
    Iyy = in3(2,:);
    Izz = in3(3,:);
    b = in3(7,:);
    g = in3(8,:);
    input_1 = in2(1,:);
    input_2 = in2(2,:);
    input_3 = in2(3,:);
    input_4 = in2(4,:);
    k = in3(4,:);
    l = in3(5,:);
    m = in3(6,:);
    omegaMax2Val = in3(9,:);
    p_syms = in1(10,:);
    phi_syms = in1(4,:);
    psi_syms = in1(6,:);
    q_syms = in1(11,:);
    r_syms = in1(12,:);
    theta_syms = in1(5,:);
    u_syms = in1(7,:);
    v_syms = in1(8,:);
    w_syms = in1(9,:);
    t2 = cos(phi_syms);
    t3 = cos(psi_syms);
    t4 = cos(theta_syms);
    t5 = sin(phi_syms);
    t6 = sin(psi_syms);
    t7 = sin(theta_syms);
    t9 = -Izz;
    t11 = -input_2;
    t12 = -input_3;
    t13 = -input_4;
    t14 = 1.0./m;
    t15 = input_1+input_2+input_3+input_4;
    t8 = r_syms.*t2;
    t10 = q_syms.*t5;
    t16 = t8+t10;
    out1 = [u_syms;v_syms;w_syms;p_syms+t16.*tan(theta_syms);q_syms.*t2-r_syms.*t5;t16./t4;-k.*omegaMax2Val.*t14.*t15.*(t5.*t6+t2.*t3.*t7);k.*omegaMax2Val.*t14.*t15.*(t3.*t5-t2.*t6.*t7);g-k.*omegaMax2Val.*t2.*t4.*t14.*t15;(q_syms.*r_syms.*(Iyy+t9)+k.*l.*omegaMax2Val.*(input_1+input_4+t11+t12))./Ixx;-(p_syms.*r_syms.*(Ixx+t9)-k.*l.*omegaMax2Val.*(input_1+input_2+t12+t13))./Iyy;-(b.*omegaMax2Val.*(input_1+input_3+t11+t13)-p_syms.*q_syms.*(Ixx-Iyy))./Izz];
end