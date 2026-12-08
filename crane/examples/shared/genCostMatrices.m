function [H,G] = genCostMatrices(Gamma,Phi,Q,R,P,N)
%% cost function matrices
% Gamma and Phi are the prediction matrices
% Q is the stage cost weight on the states, i.e. x'Qx
% R is the stage cost weight on the inputs, i.e. u'Ru
% P is the terminal weight on the final state
Psi=kron(speye(N),R);
Omega=kron(speye(N-1),Q);
Omega=blkdiag(Omega,P);
H=2*(Psi + Gamma'*Omega*Gamma);
G=2*Gamma'*Omega*Phi;
end