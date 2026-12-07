function nextState = predictStateEstimation(x, inputs, param)
    paramEstimates = inputs(1:8,:);
    u = inputs(9:end,:);

    paramEstimates = paramEstimates .* param.nominalValues;
    paramEstimates = [paramEstimates(1:7); param.gVal; paramEstimates(8)];

    % x, u, param.Ts, paramEstimates
    nextState = predictState(x, u, param.Ts, paramEstimates);
end

