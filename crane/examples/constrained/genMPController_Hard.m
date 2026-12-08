function [u,status,iA1] = genMPController_Hard(H,G,F,bb,J,L,x,xTarget,m,iA)
% H       - quadratic term in the cost function (Linv if using mpcActiveSetSolver).
% G       - matrix in the linear term in the cost function.
% F       - LHS of the inequalities term.
% bb      - RHS of the inequalities term.
% J       - RHS of inequalities term.
% L       - RHS of inequalities term. Use this to shift constraints around target point
% x       - current state
% xTarget - target equilibrium point.
% m       - Number of inputs.
% iA      - active inequalities, see doc mpcqpsolver
%
% u is the first input vector u_0 in the sequence [u_0; u_1; ...; u_{N-1}]; 
% In other words, u is the value of the receding horizon control law
% evaluated with the current state x0 and target xTarget

% Please read the documentation on mpcqpsolver to understand how it is
% suppose to be used. Use iA and iA1 to pass the active inequality vector 

% Sample:
% opt = mpcqpsolverOptions;
% opt.IntegrityChecks = false;% for code generation
% [x,status,iA1,lambda] = mpcqpsolver(Linv,f,A,b,Aeq,beq,iA,options)

% your code here
% status=0;
% u0=[0 0]';
% iA1=false(size(b));

%opt.MaxIter = 200; % mpcqpsolver
opt.MaxIterations = 200;
opt.IntegrityChecks = false;%% for code generation
%opt.FeasibilityTol = 1e-3; % mpcqpsolver
opt.ConstraintTolerance = 1e-3;
opt.DataType = 'double';
opt.UseHessianAsInput = false;
b = bb+J*x+L*xTarget;
%[U,status,iA1]=mpcqpsolver(H,G*(x-xTarget),-F,-b,[],zeros(0,1),iA,opt); 
[U,status,iA1]=mpcActiveSetSolver(H,G*(x-xTarget),F,b,[],zeros(0,1),iA,opt);
u=U(1:m);
end

% Remember to copy paste your code from here to the Simulink model. 