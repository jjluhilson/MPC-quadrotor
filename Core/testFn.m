function [A,B] = testFn(x,u,Ts,paramEstimates)
    k1 = Derivative(x, u, paramEstimates);
    k2 = Derivative(x + (Ts/2)*k1, u, paramEstimates);
    k3 = Derivative(x + (Ts/2)*k2, u, paramEstimates);
    % k4 = Derivative(x + Ts*k3, u, paramEstimates);
    % disp('test');
    [A,B] = JacobianAB(x,u,paramEstimates);
    [C,D] = JacobianAB(x + (Ts/2)*k1,u,paramEstimates);
    A = A + 2*C;
    B = B + 2*D;
    [C,D] = JacobianAB(x + (Ts/2)*k2,u,paramEstimates);
    A = A + 2*C;
    B = B + 2*D;
    [C,D] = JacobianAB(x + Ts*k3,u,paramEstimates);
    A = A + 2*C;
    B = B + 2*D;

    A = Ts/6 * A;
    B = Ts/6 * B;


    % (Ts/6)*(JacobianAB(x,u,paramEstimates) + 2*JacobianAB(x + (Ts/2)*k1,u,paramEstimates) + 2*JacobianAB(x + (Ts/2)*k2,u,paramEstimates) + JacobianAB(x + Ts*k3,u,paramEstimates))
    % [A,B] = [eye(length(x)), zeros(length(u))] + (Ts/6)*(JacobianAB(x,u,tmp) + 2*JacobianAB(x + (Ts/2)*k1,u,tmp) + 2*JacobianAB(x + (Ts/2)*k2,u,tmp) + JacobianAB(x + Ts*k3,u,tmp));
end

