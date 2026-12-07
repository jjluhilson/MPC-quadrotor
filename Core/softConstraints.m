function c = softConstraints(U, x0, time, previous_u, param, paramEstimates, box_margin, ellipse_margin)
    % Reshape U into a matrix of control inputs

    equilibrium_u = paramEstimates(6) * paramEstimates(8) / (4 * paramEstimates(4) * paramEstimates(9));

    % Calculate the cumulative thrust constraint
    iterations_left = min(ceil((param.Tf - time)/param.Ts), param.horizon);
    previous_sum = sum(previous_u - ones(size(previous_u)).*equilibrium_u, 'all');
    cumulative_sum = sum(U(:,1:iterations_left) - ones(size(U(:,1:iterations_left))).*equilibrium_u, 'all');
    cThrust = (previous_sum + cumulative_sum) * param.Ts - param.maxThrust + 0.005;

    % Simulate the system over the horizon
    X = zeros(12, param.horizon); 
    X(:,1) = x0;
    for k = 1:param.horizon
        X(:,k+1) = predictState(X(:,k), U(:,k), param.Ts, paramEstimates);
    end

    X = X(:, 2:end); % take initial condition out of constraints

    % Calculate the cross product constraints
    [cross1, cross2, cross3, cross4] = crossProducts(X(1,:), X(2,:), param.box.bot, box_margin);

    % Calculate the height constraints
    Z = (X(3,:) + 0.024);
    ZNeg = (-X(3,:) + param.box.h + 0.016);

    % ellipseConstraints will be an array of same size as amount of
    % ellipses * state horizon to evaluate over
    ellipseConstraints = zeros(1,length(param.ellipses) * size(X,2));
    for i = 1:length(param.ellipses)
    % for i = 1:4
        ellipseConstraints(1, 1+(i-1)*(size(X,2)) : (i)*(size(X,2))) = inEllipse(X(1,:), X(2,:), X(3,:), param.ellipses{i}.a, param.ellipses{i}.b, param.ellipses{i}.xc, param.ellipses{i}.yc, param.ellipses{i}.h, ellipse_margin, 0.02);
    end

    cThrust=10*cThrust;
    % cThrust = 0;

    % Combine all constraints
    c = [cThrust cross1 cross2 cross3 cross4 Z ZNeg ellipseConstraints];
    % c = [cross1 cross2 cross3 cross4 Z ZNeg ellipseConstraints];
end

