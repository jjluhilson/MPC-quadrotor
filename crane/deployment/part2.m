clear variables
close all

% Locate the supplied deployment framework relative to this script.
scriptDirectory = fileparts(mfilename('fullpath'));
addpath(scriptDirectory, fullfile(scriptDirectory, 'protectedDependencies'));


%% Set up controller

% Sampling time
Ts=1/20;

% Horizon length
N=ceil(1/Ts);

% Target point
xTarget=[0.3 0 0.3 0 0 0 0 0]';

% Switch between hard constraints and soft constraints
%   Set to 1 to use hard constraints
%   Set to 0 to use soft constraints
hardConstraints=1;

% State constraints
cl=[-0.1;        % X state lower bound
    -0.1;        % Y state lower bound
    -20*pi/180;  % Theta state lower bound (in radians)
    -20*pi/180]; % Psi state lower bound (in radians)

ch=[0.4;       % X state upper bound
    0.4;       % Y state upper bound
    20*pi/180;   % Theta state upper bound (in radians)
    20*pi/180];  % Psi state upper bound (in radians)

% Input constraints
ul=[-1.0;     % X input lower bound
    -1.0];    % Y input lower bound

uh=[1.0;      % X input upper bound
    1.0];     % Y input upper bound

% Weight for exact penalty term in soft constraints
rho = 1e0;

% State weighting matrix
Q=eye(8);
Q(1, 1) = 25;       % X
Q(2, 2) = 5;        % X dot
Q(3, 3) = 25;       % Y
Q(4, 4) = 5;        % Y dot
Q(5, 5) = 10;       % Theta
Q(6, 6) = 0;        % Theta dot
Q(7, 7) = 10;       % Phi
Q(8, 8) = 0;        % Phi dot

% Input weighting matrix
R=eye(2);
R(1, 1) = 5;      % X input
R(2, 2) = 5;      % Y input

% Terminal state matrix
P=eye(8);
P(1, 1) = 25;       % X
P(2, 2) = 5;        % X dot
P(3, 3) = 25;       % Y
P(4, 4) = 5;        % Y dot
P(5, 5) = 10;       % Theta
P(6, 6) = 0;        % Theta dot
P(7, 7) = 10;       % Phi
P(8, 8) = 0;        % Phi dot

%% Deploy
runConstrained(Ts, N, xTarget, hardConstraints, cl, ch, ul, uh, rho, Q, R, P)

