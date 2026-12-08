function [F,J,L]=genConstraintMatrices(DD,EE,Gamma,Phi,N)
Nn = size(DD,2);
n = Nn/N;
Nm = size(EE,2);
m = Nm/N;

Phit = [eye(n); Phi(1:(N-1)*n,:)];
Gammat = [zeros(n,N*m); Gamma(1:(N-1)*n,:)];

F = DD*Gammat+EE;
J = -DD*Phit;
L = -J-DD*kron(ones(N,1),eye(n));
end