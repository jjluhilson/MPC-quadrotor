function [cost, gradient] = computeCostAndGradient(states, inputs, param, normalisedParamEstimates)
    % Reshape inputs into a matrix of control inputs
    % U = reshape(inputs, 4, []);
    U = inputs(:, 2:end);
    
    % Denormalize parameter estimates
    paramEstimates = normalisedParamEstimates .* param.nominalValues;

    % Add gravity parameter (if needed)
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % Simulate the system over the estimation horizon
    estimation_horizon = size(U, 2);
    X = zeros(12, estimation_horizon + 1);
    X(:, 1) = states(:, 1);

    for k = 1:estimation_horizon
        X(:, k + 1) = predictState(X(:, k), U(:, k), param.Ts, paramEstimates);
    end

    % Calculate estimation error
    estimation_error = abs(X - states);

    % Weighted estimation error
    weighted_estimation_error = estimation_error(:, 1:end-1)' * eye(size(states, 1)) * estimation_error(:, 1:end-1);

    % Weighted terminal error
    weighted_terminal_error = estimation_error(:, end)' * 5 * eye(size(states, 1)) * estimation_error(:, end);

    % Total cost
    cost = norm(weighted_estimation_error(1:end), 2)^2 + norm(weighted_terminal_error, 2)^2

    % Compute gradient using finite differences
    gradient = zeros(size(normalisedParamEstimates));
    epsilon = 1e-9; % Finite difference step size

    for i = 1:length(normalisedParamEstimates)
        paramPerturbed = normalisedParamEstimates;
        paramPerturbed(i) = paramPerturbed(i) + epsilon;
        
        paramPerturbed = paramPerturbed .* param.nominalValues;
        paramPerturbed = [paramPerturbed(1:7); param.gVal; paramPerturbed(8)];

        % Simulate the system with perturbed parameters
        X_perturbed = zeros(12, estimation_horizon + 1);
        X_perturbed(:, 1) = states(:, 1);

        for k = 1:estimation_horizon
            X_perturbed(:, k + 1) = predictState(X_perturbed(:, k), U(:, k), param.Ts, paramPerturbed);
        end

        % Calculate estimation error with perturbed parameters
        estimation_error_perturbed = abs(X_perturbed - states);

        % Weighted estimation error with perturbed parameters
        weighted_estimation_error_perturbed = estimation_error_perturbed(:, 1:end-1)' * eye(size(states, 1)) * estimation_error_perturbed(:, 1:end-1);

        % Weighted terminal error with perturbed parameters
        weighted_terminal_error_perturbed = estimation_error_perturbed(:, end)' * 5 * eye(size(states, 1)) * estimation_error_perturbed(:, end);

        % Total cost with perturbed parameters
        cost_perturbed = norm(weighted_estimation_error_perturbed(1:end), 2)^2 + norm(weighted_terminal_error_perturbed, 2)^2;

        % Finite difference gradient
        cost_perturbed
        cost
        cost_perturbed-cost
        gradient(i) = (cost_perturbed - cost) / epsilon
    end
end







