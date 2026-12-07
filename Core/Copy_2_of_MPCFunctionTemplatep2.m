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
    param.horizon = 7;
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
        time = 0;
        paramEstimates = param.nominalValues;
        prevStates = y;
        Uopt_prev = param.equilibrium_u_vector';
        Xopt_prev = y';
    else
        prevStates = [prevStates y];
    end

    %% Estimation problem
    if (size(u_prev,2) > 4)

        estimationCostFunction = @(param_estimates) estimation_cost_function(prevStates, u_prev, param, param_estimates);
        
        normalisedParamEstimates = paramEstimates ./ param.nominalValues;
        options = optimset('Display', 'off', 'MaxIter', 100, 'TolFun', 1e-6);
        newNormalisedParamEstimates = fminsearch(estimationCostFunction, normalisedParamEstimates, options);

        % Denormalize the parameter estimates
        paramEstimates = newNormalisedParamEstimates .* param.nominalValues;

    end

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
    nlobj.Model.StateFcn = @(x, u) predictState(x, u, param.Ts, [paramEstimates(1:7); param.gVal; paramEstimates(8)]);
    nlobj.Model.IsContinuousTime = false;
    nlobj.Model.OutputFcn = @(x,u) x;

    % nlobj.Optimization.CustomIneqConFcn = @(X,U,e,data) hardConstraints(X, U, data, time, u_prev, param, paramEstimates);
    
    options = nlmpcmoveopt;
    options.X0 = Xopt_prev;
    options.MV0 = Uopt_prev;

    % Define cost function (minimize deviation from target state)
    nlobj.Optimization.CustomCostFcn = @(X, U, e, data) control_cost_function(X, U, e, data, param, paramEstimates, time, u_prev);


    % Validate the nonlinear MPC object
    x0 = [param.start'; zeros(9,1)]; % Initial state
    u0 = param.equilibrium_u_vector;      % Initial control input

    validateFcns(nlobj, x0, u0);
    % Compute control input
    [u, opt, info] = nlmpcmove(nlobj, y, u_prev(:,end), [param.target zeros(1,9)], [], options);
    u = min(1, max(0, u)); % weird error where I got -0
    
    u_prev = [u_prev u];
    % Uopt_prev = [info.MVopt(2:end,:); info.MVopt(end,:)];
    % Xopt_prev = [info.Xopt(2:end,:); predictState(info.Xopt(end,:)',info.MVopt(end,:)',param.Ts,[paramEstimates(1:7); param.gVal; paramEstimates(8)])'];
    Uopt_prev = opt.MV0;
    Xopt_prev = opt.X0;
    time = time + param.Ts;

end % End of myMPController


function cineq = hardConstraints(X, U, data, time, u_prev, param, paramEstimates)
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];
    % equilibrium_u = paramEstimates(6) * paramEstimates(8) / (4 * paramEstimates(4) * paramEstimates(9));
    
    % % Calculate the cumulative thrust constraint
    % iterations_left = min(ceil((param.Tf - time)/param.Ts), param.horizon);
    % previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    % cumulative_sum = sum(U(1:iterations_left,:) - ones(size(U(1:iterations_left,:))).*equilibrium_u, 'all');
    % % cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust;
    % cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust + 0.005;


    % Calculate the cross product constraints
    [cross1, cross2, cross3, cross4] = crossProducts(X(:,1), X(:,2), param.box.bot, 0);

    % Calculate the height constraints
    Z = X(:,3);
    ZNeg = -X(:,3) + param.box.h;

    cineq = [max([cross1; cross2; cross3; cross4; Z; ZNeg])];
end

function cost = control_cost_function(X, U, e, data, param, paramEstimates, time, u_prev)
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    x0 = X(1,:);

    % Calculate the state error
    state_error = X(2:end-1,:) - data.References(end,:);
    
    weights = [50 50 50 1 1 1 3 3 3 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error * diag(weights) * state_error';

    final_weights = [200 200 200 1 1 1 50 50 50 1 1 1]; % Higher weights for first 3
    final_error = abs(X(end,:) - data.References(end,:));
    final_value_error = final_error * diag(final_weights) * final_error';

    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error(1:end), 2)^2 + norm(final_value_error, 2)^2;

    % constraint violation cost
    rho = 1e4;
    violations = max(softConstraints(X, U, time, u_prev, param, paramEstimates, 0.0008, 0.05), 0);
    violations_cost = norm(violations, 2)^2;
    


    % Extra violations
    interpolation = 10;
    Xinterpolated = zeros(2 * interpolation + 1, 12); 
    Xinterpolated(1,:) = x0;
    for k = 1:2 * interpolation + 1
        Xinterpolated(k+1,:) = predictState(Xinterpolated(k,:)', U(ceil(k/interpolation),:)', param.Ts/interpolation, paramEstimates);
    end

    ellipseConstraints = zeros(length(param.ellipses),1);
    for i = 1:length(param.ellipses)
        ellipseConstraints(1+(i-1)*(size(Xinterpolated,1)) : (i)*(size(Xinterpolated,1)),1) = inEllipse(Xinterpolated(:,1), Xinterpolated(:,2), Xinterpolated(:,3), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0.01, 0.005);
    end

    ellipseInitialViolationCost = norm(max(ellipseConstraints(1:end), 0),2)^2;

    % [cross1inter, cross2inter, cross3inter, cross4inter] = crossProducts(Xinterpolated(:,1), Xinterpolated(:,2), param.box.bot, 0.0008);

    % lateralInitialViolationCost = norm(max([cross1inter; cross2inter; cross3inter; cross4inter], 0),2)^2;

    % Zinterpolated = Xinterpolated(:,3) + 0.024;
    % ZNeg = -Xinterpolated(:,3) + param.box.h + 0.024;

    % heightInitialViolationConstraint = norm([max(Zinterpolated,0); max(ZNeg,0)],2)^2;
    
    % if (abs(X(1,1) - param.target(1)) < param.eps_t && abs(X(1,2) - param.target(2)) < param.eps_t && abs(X(1,3) - param.target(3)) < param.eps_t)
    %     xTerminal = abs(X(:,1) - param.target(1));
    %     yTerminal = abs(X(:,2) - param.target(2));
    %     zTerminal = abs(X(:,3) - param.target(3));
    %     terminalBoxCost = norm(xTerminal + yTerminal + zTerminal, 2)^2;
    % else
    %     terminalBoxCost = 0;
    % end







    % Total cost
    % cost = state_cost;
    % cost = state_cost + rho * violations_cost;
    % rho * violations_cost
    % state_cost
    % rho*violations_cost
    % cost = state_cost + rho * violations_cost;
    cost = state_cost + rho * violations_cost + 2e5 * ellipseInitialViolationCost;
    % cost = state_cost + rho * violations_cost + 2e5 * ellipseInitialViolationCost + 1e7 * lateralInitialViolationCost + 1e6 * heightInitialViolationConstraint + 1e8 * terminalBoxCost;
    % cost = state_cost + rho * e;
end

function cineq = softConstraints(X, U, time, previous_u, param, paramEstimates, box_margin, ellipse_margin)
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];
    equilibrium_u = paramEstimates(6) * paramEstimates(8) / (4 * paramEstimates(4) * paramEstimates(9));
    
    % Calculate the cumulative thrust constraint
    iterations_left = min(ceil((param.Tf - time)/param.Ts), param.horizon);
    previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    cumulative_sum = sum(U(1:iterations_left,:) - ones(size(U(1:iterations_left,:))).*equilibrium_u, 'all');
    % cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust;
    cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust + 0.005;
    

    % Calculate the cross product constraints
    [cross1, cross2, cross3, cross4] = crossProducts(X(:,1), X(:,2), param.box.bot, box_margin);

    % Calculate the height constraints
    Z = (X(:,3) + 0.024);
    ZNeg = (-X(:,3) + param.box.h + 0.016);
    % Z = (X(:,3));
    % ZNeg = (-X(:,3) + param.box.h);
    % Z = (X(:,3));
    % ZNeg = (-X(:,3) + param.box.h);

    % ellipseConstraints will be an array of same size as amount of
    % ellipses * state horizon to evaluate over
    ellipseConstraints = zeros(length(param.ellipses) * size(X,1),1);
    for i = 1:length(param.ellipses)
    % for i = 1:4
        ellipseConstraints(1+(i-1)*(size(X,1)) : (i)*(size(X,1)),1) = inEllipse(X(:,1), X(:,2), X(:,3), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, ellipse_margin, 0.02);
    end

    % ellipseConstraints = ellipseConstraints * 1.2;

    cThrust=10*cThrust;
    % cThrust = 0;

    % Combine all constraints
    cineq = [cThrust; cross1; cross2; cross3; cross4; Z; ZNeg; ellipseConstraints];
    % max(cineq)
    % c = [cross1 cross2 cross3 cross4 Z ZNeg ellipseConstraints];
end


function cost = estimation_cost_function(states, inputs, param, paramEstimates)
    % Reshape U into a matrix of control inputs
    U = reshape(inputs, 4, []);
    U = U(:,2:end);

    paramEstimates = paramEstimates .* param.nominalValues;

    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % Simulate the system over the estimation horizon - currently all
    % inputs
    estimation_horizon = size(U,2);
    X = zeros(12, estimation_horizon+1);
    X(:,1) = states(:,1);
    for k = 1:estimation_horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    estimation_error = abs(X - states);

    weighted_estimation_error = estimation_error(:,1:end-1)' * eye(size(states,1)) * estimation_error(:,1:end-1);

    weighted_terminal_error = estimation_error(:,end)' * 5*eye(size(states,1)) * estimation_error(:,end);

    cost = norm(weighted_estimation_error, 2)^2 + norm(weighted_terminal_error, 2)^2;
end

function nextState = predictState(x, u, Ts, paramEstimates)
    % RK4 integration

    k1 = Derivative(x, u, paramEstimates);
    k2 = Derivative(x + (Ts/2)*k1, u, paramEstimates);
    k3 = Derivative(x + (Ts/2)*k2, u, paramEstimates);
    k4 = Derivative(x + Ts*k3, u, paramEstimates);

    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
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

function ellipseConstraints = inEllipse(X, Y, Z, a, b, xc, yc, h, ellipseMargin, heightMargin)
    ellipseConstraints = 1 - ((X - xc)/a).^2 - ((Y - yc)/b).^2 + ellipseMargin;

    heightConstraints = 5 * (Z - h + heightMargin);
    ellipseConstraints = min(ellipseConstraints, heightConstraints);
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