function cost = estimation_cost_function_fmincon(states, inputs, param, paramEstimates)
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