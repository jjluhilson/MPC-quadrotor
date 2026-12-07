function u = myMPController(param, y)
    persistent u_prev
    persistent time
    persistent Uopt_prev
    persistent paramEstimates
    persistent prevStates
    if isempty(u_prev)
        u_prev = param.equilibrium_u_vector; % modify to start with zero and calculate thrust constraint etc. from after t=0
        Uopt_prev = repmat(param.equilibrium_u_vector, param.horizon, 1);
        time = 0;
        paramEstimates = param.nominalValues;
        prevStates = y;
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

    % Define bounds for control inputs
    lb = zeros(nu * param.horizon, 1);
    ub = ones(nu * param.horizon, 1);

    % Solve the optimization problem
    options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp', 'MaxIterations', 400, 'MaxFunctionEvaluations', 100*size(Uopt_prev,1));
    nonlcon = @(U) hardConstraints(U, y, time, u_prev, param, paramEstimates);
    costFunction = @(U) control_cost_function(U, y, [param.target'; zeros(9,1)], param, paramEstimates, time, u_prev);
    [U_opt, ~, ~, ~] = fmincon(costFunction, Uopt_prev, [], [], [], [], lb, ub, nonlcon, options);
    % Extract the first control input
    u = U_opt(1:nu);


    U = reshape(U_opt, [], param.horizon);

    % Clip control inputs to [0, 1] to avoid numerical issues
    u = min(1, max(0, u));

    % Update persistent variables
    u_prev = [u_prev; u];
    Uopt_prev = [U_opt(nu+1:end);U_opt(end-nu+1:end)];
    time = time + param.Ts;
end

