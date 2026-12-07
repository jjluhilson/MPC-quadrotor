function nextState = predictState(x, u, Ts, paramEstimates)
    % RK4 integration
    k1 = Derivative(x, u, paramEstimates);
    k2 = Derivative(x + (Ts/2)*k1, u, paramEstimates);
    k3 = Derivative(x + (Ts/2)*k2, u, paramEstimates);
    k4 = Derivative(x + Ts*k3, u, paramEstimates);
    nextState = x + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
end

