function [Gamma,Phi] = genPrediction(A,B,N)
% prediction matrices;
% this is the corrected version
[n m]=size(B);
Atilde = [A; zeros(n*(N-1),n)];
Bbar = kron(eye(N),B);
Abar = eye(N*n) - [zeros(n,n*N); kron(eye(N-1),A) zeros(n*(N-1),n)];
Phi = Abar\Atilde;
Gamma = Abar\Bbar;
end