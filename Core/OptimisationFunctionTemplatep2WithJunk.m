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
    persistent u_prev
    persistent time
    persistent Uopt_prev
    persistent paramEstimates
    persistent prevStates
    persistent goAbove
    if isempty(u_prev)
        u_prev = param.equilibrium_u_vector; % modify to start with zero and calculate thrust constraint etc. from after t=0
        Uopt_prev = repmat(param.equilibrium_u_vector, param.horizon, 1);
        time = 0;
        paramEstimates = param.nominalValues;
        prevStates = y;
        goAbove = true;
    else
        prevStates = [prevStates y];
    end

    % Define system dimensions
    nu = 4;  % Number of control inputs


    % Estimation - only estimate after first actual control input decided
    if (size(u_prev,1) > 4)
    
        estimationCostFunction = @(param_estimates) estimation_cost_function(prevStates, u_prev, param, param_estimates);
        % Define bounds for control inputs
        lbEstimate = ones(size(param.nominalValues)) * 0.9;
        ubEstimate = ones(size(param.nominalValues)) * 1.1;
    
        % paramEstimates
        normalisedParamEstimates = paramEstimates ./ param.nominalValues;
        newNormalisedParamEstimates = fmincon(estimationCostFunction, normalisedParamEstimates, [], [], [], [], lbEstimate, ubEstimate);
        newParamEstimates = newNormalisedParamEstimates .* param.nominalValues;
    
        paramEstimates = newParamEstimates;
    end


    % Define the cost function
    % costFunction = @(U) control_cost_function(U, y, [param.target'; zeros(9,1)], param, paramEstimates);

    % Define bounds for control inputs
    lb = zeros(nu * param.horizon, 1);
    ub = ones(nu * param.horizon, 1);
    % Solve the optimization problem
    % options = optimoptions('fmincon', 'Algorithm', 'sqp', 'MaxIterations', 1000, 'MaxFunctionEvaluations', 300*size(Uopt_prev,1));
    % options = optimoptions('fmincon', 'Algorithm', 'sqp', 'MaxIterations', 400, 'MaxFunctionEvaluations', 100*size(Uopt_prev,1));
    % options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp', 'MaxIterations', 400, 'MaxFunctionEvaluations', 100*size(Uopt_prev,1));
    options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp', 'MaxIterations', 400, 'MaxFunctionEvaluations', 100*size(Uopt_prev,1));
    % options = optimoptions('fmincon', 'Display', 'off', 'MaxIterations', 1000, 'MaxFunctionEvaluations', 300*size(Uopt_prev,1));
    % options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');
    exitflag = -5;

    % options.ConstraintTolerance = 1e-6;

    % ellipseMargin = 0.05;
    wideEllipseMargin = 0.2;
    % ellipseMargin = [0.1 0.05 0.04 0.03 0.02 0.01 0];
    ellipseMargin = [0.1 0.08 0.05 0.03 0.01 0];
    boxMargin = 0.0008;
    % boxMargin = 0.01;
    % time

    % if goAbove
    %     nonlcon = @(U) ineqConstraints(U, y, time, u_prev, param, paramEstimates, boxMargin, wideEllipseMargin);
    %     [U_opt, ~, exitflag, output] = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, nonlcon, options);
    %     % disp('iter');
    %     if (exitflag <= 0)
    %         goAbove = false;
    %     else
    %         wideEllipseMargin
    %     end
    % end

    % if (~goAbove)
    % for i = 1:length(ellipseMargin)
        % nonlcon = @(U) ineqConstraints(U, y, time, u_prev, param, paramEstimates, boxMargin, ellipseMargin(i));
    nonlcon = @(U) hardConstraints(U, y, time, u_prev, param, paramEstimates);
    % nonlcon = @(U) 
    costFunction = @(U) control_cost_function(U, y, [param.target'; zeros(9,1)], param, paramEstimates, time, u_prev);
    % [U_opt, ~, exitflag, output] = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, [], options);
    [U_opt, ~, exitflag, output] = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, nonlcon, options);
        % disp('iter');

        % if (exitflag > 0)
        %     break
        % end
    % end
    % ellipseMargin(i)
    % end

    % while (exitflag < 0 && ellipseMargin > 0)
    %     % ellipseMargin = ellipseMargin * 0.5;
    %     ellipseMargin = max(ellipseMargin - 0.01, 0);
    %     % boxMargin = max(boxMargin - 0.0002, 0);
    %     % Define the nonlinear constraints
    %     nonlcon = @(U) ineqConstraints(U, y, time, u_prev, param, paramEstimates, boxMargin, ellipseMargin);
    %     [U_opt, ~, exitflag, output] = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, nonlcon, options);
    %     % exitflag
    %     % options.ConstraintTolerance
    %     output.bestfeasible
    % end
    % boxMargin
    % ellipseMargin(i)
    % Extract the first control input
    u = U_opt(1:nu);


    U = reshape(U_opt, [], param.horizon);

    % Simulate the system over the horizon
    X = zeros(12, param.horizon+1);
    X(:,1) = y;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, [paramEstimates(1:7); param.gVal; paramEstimates(8)]);
    end

    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, boxMargin);
    % X(1,:)
    % [cross1 cross2 cross3 cross4]
    for i = 1:length(param.ellipses)
        violation = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0, 0);
        if (any(violation > 0))
            violation
        end

        violation2 = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0.05, 0.01);
        if (any(violation > 0))
            violation2
        end
    end
    % exitflag

    % Clip control inputs to [0, 1] to avoid numerical issues
    u = min(1, max(0, u));

    % Update persistent variables
    u_prev = [u_prev; u];
    Uopt_prev = [U_opt(nu+1:end);U_opt(end-nu+1:end)];
    time = time + param.Ts;
end

function cost = control_cost_function(U, x0, target, param, paramEstimates, time, u_prev)
    % Reshape U into a matrix of control inputs
    U = reshape(U, [], param.horizon);

    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % Simulate the system over the horizon
    X = zeros(12, param.horizon+1);
    X(:,1) = x0;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    % constraint violation cost
    rho = 1e4;
    violations = max(softConstraints(U, x0, time, u_prev, param, paramEstimates, 0.0008, 0.11), 0);
    violations_cost = norm(violations, 2)^2;


    % X
    % Calculate the state error
    state_error = abs(X(:,2:end-1) - target);

    % Define weights for the states (adjust these as needed)
    weights = [50 50 50 1 1 1 3 3 3 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error' * diag(weights) * state_error;

    final_weights = [200 200 200 1 1 1 50 50 50 1 1 1]; % Higher weights for first 3
    final_error = abs(X(:,end) - target);
    final_value_error = final_error' * diag(final_weights) * final_error;
    % norm(final_value_error, 2)^2
    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error, 2)^2 + norm(final_value_error, 2)^2;

    
    % Extra violations
    interpolation = 10;
    Xinterpolated = zeros(12, 2 * interpolation + 1); 
    Xinterpolated(:,1) = x0;
    % disp('ahh');
    for k = 1:2 * interpolation + 1
        % ceil(k/interpolation)
        Xinterpolated(:,k+1) = predictState(Xinterpolated(:,k), U(:,ceil(k/interpolation)), param.Ts/interpolation, paramEstimates);
    end

    ellipseConstraints = zeros(1,length(param.ellipses));
    for i = 1:length(param.ellipses)
    % for i = 1:4
        ellipseConstraints(1, 1+(i-1)*(size(Xinterpolated,2)) : (i)*(size(Xinterpolated,2))) = inEllipse(Xinterpolated(1,:), Xinterpolated(2,:), Xinterpolated(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0.05, 0.01);
    end    

    ellipseInitialViolationCost = norm(max(ellipseConstraints, 0),2)^2;

    % [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.0010);
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.005);

    lateralInitialViolationCost = norm(max([cross1 cross2 cross3 cross4], 0),2)^2;

    Zinterpolated = Xinterpolated(3,:) + 0.024;
    ZNeg = -Xinterpolated(3,:) + param.box.h + 0.024;

    heightInitialViolationConstraint = norm([max(Zinterpolated,0) max(ZNeg,0)],2)^2;

    % Total cost
    cost = state_cost + rho * violations_cost + 2e5 * ellipseInitialViolationCost + 1e6 * lateralInitialViolationCost + 1e6 * heightInitialViolationConstraint;
end

function cost = estimation_cost_function(states, inputs, param, paramEstimates)
    % Reshape U into a matrix of control inputs
    U = reshape(inputs, 4, []);
    U = U(:,2:end);

    % paramEstimates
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

function c = softConstraints(U, x0, time, previous_u, param, paramEstimates, box_margin, ellipse_margin)
    % Reshape U into a matrix of control inputs
    % U = reshape(U, [], param.horizon);

    % paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % equilibrium_u = paramEstimates.mVal * paramEstimates.gVal / (4 * paramEstimates.kVal * paramEstimates.omegaMax2Val);
    equilibrium_u = paramEstimates(6) * paramEstimates(8) / (4 * paramEstimates(4) * paramEstimates(9));
    % Calculate the cumulative thrust constraint
    iterations_left = min(ceil((param.Tf - time)/param.Ts), param.horizon);
    previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    cumulative_sum = sum(U(:,1:iterations_left) - ones(size(U(:,1:iterations_left))).*equilibrium_u, 'all');
    cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust;

    % Simulate the system over the horizon
    X = zeros(12, param.horizon); 
    X(:,1) = x0;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    X = X(:, 2:end); % take initial condition out of constraints

    % Calculate the cross product constraints
    % [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.0008);
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, box_margin);

    % Calculate the height constraints
    Z = (X(3,:) + 0.024);
    ZNeg = (-X(3,:) + param.box.h + 0.016);
    % Z = X(3,:);
    % ZNeg = -Z + param.box.h;

    % ellipseConstraints will be an array of same size as amount of
    % ellipses * state horizon to evaluate over
    ellipseConstraints = zeros(1,length(param.ellipses) * size(X,2));
    % ellipseConstraints = zeros(1,4 * size(X,2));
    for i = 1:length(param.ellipses)
    % for i = 1:4
        ellipseConstraints(1, 1+(i-1)*(size(X,2)) : (i)*(size(X,2))) = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, ellipse_margin, 0.02);
    end

    % ellipseConstraints

    % Combine all constraints
    c = [cThrust cross1 cross2 cross3 cross4 Z ZNeg ellipseConstraints];
    % c = [cross1 cross2 cross3 cross4 Z ZNeg ellipseConstraints];
end

function [c,ceq] = hardConstraints(U, x0, time, previous_u, param, paramEstimates)
    % Reshape U into a matrix of control inputs
    U = reshape(U, [], param.horizon);

    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % % equilibrium_u = paramEstimates.mVal * paramEstimates.gVal / (4 * paramEstimates.kVal * paramEstimates.omegaMax2Val);
    % equilibrium_u = paramEstimates(6) * paramEstimates(8) / (4 * paramEstimates(4) * paramEstimates(9));
    % % Calculate the cumulative thrust constraint
    % iterations_left = min(ceil((param.Tf - time)/param.Ts), param.horizon);
    % previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    % cumulative_sum = sum(U(:,1:iterations_left) - ones(size(U(:,1:iterations_left))).*equilibrium_u, 'all');
    % cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust;

    % Simulate the system over the horizon
    % interpolation = 10;
    % X = zeros(12, 2 * interpolation + 1); 
    % X(:,1) = x0;
    % % disp('ahh');
    % for k = 1:2 * interpolation + 1
    %     % ceil(k/interpolation)
    %     X(:,k+1) = predictState(X(:,k), U(:,ceil(k/interpolation)), param.Ts/interpolation, paramEstimates);
    % end

    % X
    

    % Simulate the system over the horizon
    X = zeros(12, param.horizon); 
    X(:,1) = x0;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    X = X(:, 2:end); % take initial condition out of constraints

    % Calculate the cross product constraints
    % [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.0008);
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0);

    % Calculate the height constraints
    Z = X(3,:);
    ZNeg = -X(3,:) + param.box.h;
    % Z = X(3,:);
    % ZNeg = -Z + param.box.h;

    % ellipseConstraints will be an array of same size as amount of
    % ellipses * state horizon to evaluate over
    % ellipseConstraints = zeros(1,length(param.ellipses) * size(X,2));
    % % ellipseConstraints = zeros(1,4 * size(X,2));
    % for i = 1:length(param.ellipses)
    % % for i = 1:4
    %     ellipseConstraints(1, 1+(i-1)*(size(X,2)) : (i)*(size(X,2))) = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0.0, 0.0);
    % end

    % ellipseConstraints

    % Combine all constraints
    c = [max([cross1 cross2 cross3 cross4 Z ZNeg])];




    % secondX = predictState(x0, U(:,1), param.Ts, paramEstimates);

    % X = X(:, 2:end); % take initial condition out of constraints

    % Calculate the cross product constraints
    % [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.0008);
    % [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0.0008);

    % Calculate the height constraints
    % Z = X(3,:) + 0.024;
    % ZNeg = -Z + param.box.h + 0.04;
    % Z = X(3,:);
    % ZNeg = -Z + param.box.h;

    % ellipseConstraints will be an array of same size as amount of
    % ellipses * state horizon to evaluate over
    % ellipseConstraints = zeros(1,length(param.ellipses) * size(X,2));
    % ellipseConstraints = zeros(1,length(param.ellipses));
    % for i = 1:length(param.ellipses)
    % % for i = 1:4
    %     ellipseConstraints(1, 1+(i-1)*(size(X,2)) : (i)*(size(X,2))) = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0, 0);
    % end
    
    % max(ellipseConstraints)


    % ellipseConstraints


    % ellipseConstraints

    % Combine all constraints
    % c = max(ellipseConstraints);
    % c = 0;
    % c = cThrust;
    ceq = 0;
end

function nextState = predictState(x, u, Ts, paramEstimates)
    % RK4 integration
    k1 = Derivative(x, u, paramEstimates);
    k2 = Derivative(x + (Ts/2)*k1, u, paramEstimates);
    k3 = Derivative(x + (Ts/2)*k2, u, paramEstimates);
    k4 = Derivative(x + Ts*k3, u, paramEstimates);
    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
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

function ellipseConstraints = inEllipse(X, Y, Z, a, b, xc, yc, h, ellipseMargin, heightMargin)
    % ellipseConstraints = 1 - ((X - xc)/a).^2 - ((Y - yc)/b).^2 + error_margin;
    % test = 2 - ((X - xc)/a).^2 - ((Y - yc)/b).^2
    % for now don't use height constraint as this only works with massive
    % error margins

    % error_margin = 0.05 was used for this
    ellipseConstraints = 1 - ((X - xc)/a).^2 - ((Y - yc)/b).^2 + ellipseMargin;
    % heightConstraints = Z - h + 0.024;
    % heightConstraints = Z - h - min(ellipseConstraints,0) + 0.02;
    % heightConstraints = 5 * (Z - h + 0.02);

    heightConstraints = 5 * (Z - h + heightMargin);
    % heightConstraints = Z - h;
    % ellipseConstraints = ellipseConstraints .* heightConstraints .* sign(max(ellipseConstraints, heightConstraints));
    ellipseConstraints = min(ellipseConstraints, heightConstraints);

    % no - min 286s worked
    % with - min 278s worked

    % height constraints massively affect computation time even if not used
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
