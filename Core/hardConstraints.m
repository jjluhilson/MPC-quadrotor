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
    X = zeros(12, param.horizon); 
    X(:,1) = x0;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    X = X(:, 2:end); % take initial condition out of constraints

    % Calculate the cross product constraints
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, 0);

    % Calculate the height constraints
    Z = X(3,:);
    ZNeg = -X(3,:) + param.box.h;

    c = [max([cross1 cross2 cross3 cross4 Z ZNeg])];
    ceq = 0;
end

