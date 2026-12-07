function nextState = predictStateAugmented(x, u, Ts, param)

    % System dynamics
    systemState = x(1:12);
    params = x(13:end) .* param.nominalValues;
    nextSystemState = predictState(systemState, u, Ts, [params(1:7); param.gVal; params(8)]);

    % Parameter dynamics (assume parameters are constant or slowly varying)
    nextParams = params ./ param.nominalValues; % No change in parameters (or add small noise for slow variation)

    % Augmented next state
    nextState = [nextSystemState; nextParams];
end

