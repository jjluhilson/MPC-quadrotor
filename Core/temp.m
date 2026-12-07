
syms input_1 input_2 input_3 input_4 Ixx Iyy Izz k l m b g omegaMax2Val
syms x y z phi_syms theta_syms psi_syms u_syms v_syms w_syms p_syms q_syms r_syms

% paramValues = [param.estimatedIxxVal param.estimatedIyyVal param.estimatedIzzVal param.estimatedkVal param.estimatedlVal param.estimatedmVal param.estimatedbVal param.gVal param.estimatedomegaMax2Val];

%R-ZYX Euler
Rz = [cos(psi_syms), -sin(psi_syms), 0;
    sin(psi_syms), cos(psi_syms), 0;
    0, 0, 1];
Ry = [cos(theta_syms), 0, sin(theta_syms);
    0, 1, 0;
    -sin(theta_syms), 0, cos(theta_syms)];
Rx = [1, 0, 0;
    0, cos(phi_syms), -sin(phi_syms);
    0, sin(phi_syms), cos(phi_syms)];

% Rotation matrix from body frame to inertial frame
R_Euler = Rz*Ry*Rx;

% Thrust force
Fz = - k * (input_1 + input_2 + input_3 + input_4)*omegaMax2Val;

% Moments
L = k * l * (input_1 - input_2 - input_3 + input_4) * omegaMax2Val;
M = k * l * (input_1 + input_2 - input_3 - input_4) * omegaMax2Val;
N = b * (-input_1 + input_2 - input_3 + input_4) * omegaMax2Val;

% Position in global frame of reference
f(1:3) = [u_syms; v_syms; w_syms];

% Euler angles rates
f(4) = p_syms + (q_syms * sin(phi_syms) + r_syms * cos(phi_syms)) * tan(theta_syms);
f(5) = q_syms * cos(phi_syms) - r_syms * sin(phi_syms);
f(6) = (q_syms * sin(phi_syms) + r_syms * cos(phi_syms)) / cos(theta_syms);

% Acceleration in inertial frame
f(7:9) = R_Euler*[0;0;Fz]/m + [0;0;g];

% Rotational Acceleration
f(10) = (L + (Iyy - Izz) * q_syms * r_syms) / Ixx;
f(11) = (M + (Izz - Ixx) * p_syms * r_syms) / Iyy;
f(12) = (N + (Ixx - Iyy) * p_syms * q_syms) / Izz;

% Replace parameters
% f = subs(f, [Ixx Iyy Izz k l m b g omegaMax2Val], paramValues);
% f = simplify(f);

% Group symbolic variables
state = [x y z phi_syms theta_syms psi_syms u_syms v_syms w_syms p_syms q_syms r_syms];
control = [input_1, input_2, input_3, input_4];
params = [Ixx Iyy Izz k l m b g omegaMax2Val];

% state
% stateIn
% 
% control
% input

% derivative = double(simplify(subs(f, [state control], [stateIn' input'])))';



% Calculate linearization
A = jacobian(f,state);
B = jacobian(f,control);

% % Create QuadrotorStateFcn.m
% matlabFunction(transpose(f),'File','DerivativeWParams',...
%     'Vars',{transpose(state),transpose(control),transpose(params)});

% Create QuadrotorStateJacobianFcn.m 
matlabFunction(A, B, 'File','MatrixDerivativeWParamsAB',...
    'Vars',{transpose(state),transpose(control),transpose(params)});