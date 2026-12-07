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

    % Calculate the state error
    state_error = abs(X(:,2:end-1) - target);

    weights = [50 50 50 1 1 1 3 3 3 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error' * diag(weights) * state_error;

    final_weights = [200 200 200 1 1 1 50 50 50 1 1 1]; % Higher weights for first 3
    final_error = abs(X(:,end) - target);
    final_value_error = final_error' * diag(final_weights) * final_error;

    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error, 2)^2 + norm(final_value_error, 2)^2;

    
    % Extra violations
    interpolation = 10;
    Xinterpolated = zeros(12, 2 * interpolation + 1); 
    Xinterpolated(:,1) = x0;
    for k = 1:2 * interpolation + 1
        Xinterpolated(:,k+1) = predictState(Xinterpolated(:,k), U(:,ceil(k/interpolation)), param.Ts/interpolation, paramEstimates);
    end

    ellipseConstraints = zeros(1,length(param.ellipses));
    for i = 1:length(param.ellipses)
        ellipseConstraints(1, 1+(i-1)*(size(Xinterpolated,2)) : (i)*(size(Xinterpolated,2))) = inEllipse(Xinterpolated(1,:), Xinterpolated(2,:), Xinterpolated(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, 0.05, 0.01);
    end    

    ellipseInitialViolationCost = norm(max(ellipseConstraints, 0),2)^2;

    [cross1inter, cross2inter, cross3inter, cross4inter] = crossProducts(Xinterpolated(1,:), Xinterpolated(2,:), param.box.bot, 0.0008);

    lateralInitialViolationCost = norm(max([cross1inter cross2inter cross3inter cross4inter], 0),2)^2;

    Zinterpolated = Xinterpolated(3,:) + 0.024;
    ZNeg = -Xinterpolated(3,:) + param.box.h + 0.024;

    heightInitialViolationConstraint = norm([max(Zinterpolated,0) max(ZNeg,0)],2)^2;
    
    if (abs(X(1,1) - param.target(1)) < param.eps_t && abs(X(2,1) - param.target(2)) < param.eps_t && abs(X(3,1) - param.target(3)) < param.eps_t)
        xTerminal = abs(X(1,:) - param.target(1));
        yTerminal = abs(X(2,:) - param.target(2));
        zTerminal = abs(X(3,:) - param.target(3));
        terminalBoxCost = norm(xTerminal + yTerminal + zTerminal, 2)^2;
    else
        terminalBoxCost = 0;
    end

    % Total cost
    cost = state_cost + rho * violations_cost + 2e5 * ellipseInitialViolationCost + 1e7 * lateralInitialViolationCost + 1e6 * heightInitialViolationConstraint + 1e8 * terminalBoxCost;
end

