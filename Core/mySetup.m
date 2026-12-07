function param = mySetup(shape)
%% Modify the following function for your setup function
    load('UAV_NominalParameters.mat');
    param.Ts = 0.14;     % This is a sample way to set your sampling time

    param.IxxVal = IxxVal;
    param.IyyVal = IyyVal;
    param.IzzVal = IzzVal;
    param.kVal = kVal;
    param.lVal = lVal;
    param.mVal = mVal;
    param.bVal = bVal;
    param.gVal = 9.81;
    param.omegaMax2Val = omegaMax2Val;

    param.nominalValues = [param.IxxVal; param.IyyVal; param.IzzVal; param.kVal; param.lVal; param.mVal; param.bVal; param.omegaMax2Val];
    
    param.start = shape.start;
    param.target = shape.target;
    param.equilibrium_u = param.mVal * param.gVal / (4 * param.kVal * param.omegaMax2Val);
    param.equilibrium_u_vector = ones(4,1) .* param.equilibrium_u;
    param.N = ceil((shape.Tt + shape.Te)/param.Ts);
    param.maxThrust = shape.ThetaMax;
    param.box = shape.constraints.rect;
    param.horizon = 15;
    param.Tf = shape.Tt + shape.Te;
    param.eps_t = shape.eps_t;
    param.ellipses = shape.constraints.ellipses; % max of 10

end % End of mySetup

%% Check Thrust and Height constraints

