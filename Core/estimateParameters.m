function paramEstimates = estimateParameters(prevStates, u_prev, paramEstimates, param)
    % Normalize initial parameter estimates
    normalisedParamEstimates = paramEstimates ./ param.nominalValues;

    % Define bounds for parameter estimates
    lbEstimate = 0.9 * ones(size(param.nominalValues));
    ubEstimate = 1.1 * ones(size(param.nominalValues));

    % Optimization settings
    maxIterations = 100;
    learningRate = 0.01;
    tolerance = 1e-3;
    maxGradient = 1.0;

    % Gradient-based optimization loop
    for iter = 1:maxIterations
        % Compute the cost and gradient
        [cost, gradient] = computeCostAndGradient(prevStates, u_prev, param, normalisedParamEstimates);
        gradient = min(max(gradient, -maxGradient), maxGradient);
        % % Display progress
        % fprintf('Iteration %d: Cost = %f\n', iter, cost);

        % Check for convergence
        if norm(gradient) < tolerance
            break;
        end

        % Update parameter estimates using steepest descent
        gradient
        normalisedParamEstimates = normalisedParamEstimates - learningRate * gradient;
        % Enforce bounds
        normalisedParamEstimates = max(lbEstimate, min(ubEstimate, normalisedParamEstimates));
    end
    normalisedParamEstimates
    % Denormalize the parameter estimates
    paramEstimates = normalisedParamEstimates .* param.nominalValues;
end


