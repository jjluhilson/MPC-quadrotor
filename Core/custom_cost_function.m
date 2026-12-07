function cost = custom_cost_function(U, x0, target, Ts, horizon)
    % Reshape U into a matrix of control inputs
    U = reshape(U, [], horizon);

    % Simulate the system over the horizon
    X = zeros(12, horizon);
    X(:,1) = x0;
    for k = 1:horizon-1
        X(:,k+1) = predictState(X(:,k), U(:,k), Ts);
    end
    % X
    % Calculate the state error
    state_error = X(:,2:end) - target;

    % Define weights for the states (adjust these as needed)
    weights = [30 30 30 1 1 1 1 1 1 1 1 1]; % Higher weights for first 3
    % Apply the weights to the state error
    weighted_state_error = state_error' * diag(weights) * state_error;

    % Calculate the weighted 2-norm of the state error
    state_cost = norm(weighted_state_error(1:end), 2)^2;

    % Total cost
    cost = state_cost;
end

