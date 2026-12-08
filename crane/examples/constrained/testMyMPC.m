clear variables
close all

% Shared coursework functions and parameter files.
scriptDirectory = fileparts(mfilename('fullpath'));
addpath(scriptDirectory, fullfile(scriptDirectory, '..', 'shared'));

clc
%% SimscapeCrane_MPC_start;
load('Params_Simscape.mat');
load('CraneParameters.mat');

%% Set sample period and prediction horizon
Ts=1/10;
Tf=1.5; % duration of prediction horizon in seconds
N=ceil(Tf/Ts); % ceiling to ensure horizon length N is an integer
runSimscape = false; % Set true after filling the model's controller block.

%% Load the dynamics matrices using a solution from last assignment
[A,B,C,~] = genCraneODE(m,M,MR,r,g,Tx,Ty,Vm,Ts);

%% Define other simulation parameters
T=6; % duration of simulation
xTarget=0.8*[xRange(2) 0 yRange(2) 0 0 0 0 0]'; % target equilibrium state
x0=[xRange(1) 0 yRange(1) 0 0 0 0 0]'; % initial state

%% Declare penalty matrices and tune them here:
Q=zeros(8);
Q(1,1)=10; % weight on X
Q(3,3)=10; % weight on Y
Q(5,5)=1; % weight on theta
Q(7,7)=1; % weight on psi   
R=eye(2)*0.01; % very small penalty on input to demonstrate hard constraints
P=Q; % terminal weight

%% Declare contraints
% Constrain only states (X,Y,theta,psi)
% Constrained vector is Dx, hence
D=zeros(4,8);D(1,1)=1;D(2,3)=1;D(3,5)=1;D(4,7)=1;

    angleConstraint=8*pi/180; % in radians

cl=[0;  0; -angleConstraint;  -angleConstraint];
ch=[0.9*xRange(2);  0.9*yRange(2);  angleConstraint;  angleConstraint];

% Input constraints (hard)
ul=[-1; -1];
uh=[1; 1];

%% Compute stage constraint matrices and vector
[Dt,Et,bt]=genStageConstraints(A,B,D,cl,ch,ul,uh);

%% Compute trajectory constraints matrices and vector
[DD,EE,bb]=genTrajectoryConstraints(Dt,Et,bt,N);

%% Compute QP constraint matrices
[Gamma,Phi] = genPrediction(A,B,N); % get prediction matrices:
[F,J,L]=genConstraintMatrices(DD,EE,Gamma,Phi,N);

%% Compute QP cost matrices
[H,G]=genCostMatrices(Gamma,Phi,Q,R,P,N);

%% Prepare cost and constraint matrices for mpcqpsolver
% Prepare cost and constraint matrices for mpcActiveSetSolver
% See doc for mpcActiveSetSolver
[Lchol,p] = chol(H,'lower');
Linv = linsolve(Lchol,eye(size(Lchol)),struct('LT',true));

%% Running a Matlab simulation and visualising the results:
MatlabSimulation
GantryResponsePlot(t,allU,x,ul,uh,cl,ch,[1 3 5 7],xTarget,'Linear simulation');

%% Run the Simulink simulation for your controller
if runSimscape
% Note that in order to test your controller you have to navigate to
% SimscapeCrane_MPChard/MPC to copy and paste your controller code inside the
% Matlab Function block
SimscapeCrane_MPChard
sim('SimscapeCrane_MPChard');

responseRHC.output=GantryCraneOutput;
responseRHC.input=GantryCraneInput;
%% visualise the performance:
GantryResponsePlot(responseRHC.output.time,responseRHC.input.signals.values,responseRHC.output.signals.values,ul,uh,cl,ch,[1 3 5 7],xTarget,'Nonlinear simulation');
end
