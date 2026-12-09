function [ course, fig ] = defaultCourse( dis, coursenum, ellipseSet )
%DEFAULTCOURSE Generate the default course for the core coursework
%   DEFAULTCOURSE(DIS, 2, ELLIPSESET) selects 'default' (four obstacles),
%   'five', 'six', 'curved' (two obstacles), or 'snake' (four obstacles).
%   Existing two-argument calls use the default set.

if nargin < 3
    ellipseSet = 'default';
end
ellipseSet = validatestring(ellipseSet, {'default', 'five', 'six', 'curved', 'snake'});
if coursenum == 1 && ~strcmp(ellipseSet, 'default')
    error('Coursework:UnsupportedEllipseSet', 'EllipseSet is available only for Part 2.');
end

if coursenum == 1
    % The course for the first part
    %9
    constraints.rect.bot = [0.00, 0.04;
                            0.5, 0.54;
                            0.54, 0.5;
                            0.04, 0.00];
    constraints.rect.h=-0.8;
    constraints.ellipses = {};

    start  = [0.05, 0.05, -0.1];
    target = [0.5, 0.5, -0.7];


    Tt   = 3.3;
    Te   = 2.7;
    ThetaMax = 0.15;
    course.perturbSize = 0.1;

    %12
    % constraints.rect.bot = [0.00, 0.00;
    %                         0.0, 0.9;
    %                         0.1, 0.9;
    %                         0.1, 0.00];
    % constraints.rect.h=-0.1;
    % constraints.ellipses = {};
    % 
    % start  = [0.05, 0.05, -0.05];
    % target = [0.05, 0.85, -0.05];
    % 
    % 
    % Tt   = 3.3;
    % Te   = 2.7;
    % ThetaMax = 0.15;
    % course.perturbSize = 0;

%     % The course for the first part
%     constraints.rect.bot = [0.00, 0.05;
%                             0.45, 0.50;
%                             0.50, 0.45;
%                             0.05, 0.00];
% %     constraints.rect.bot = [0.00, 0.01;
% %                             0.41, 0.42;
% %                             0.42, 0.41;
% %                             0.02, 0.00];
%     constraints.rect.h=-0.6;
%     constraints.ellipses = {};
% 
%     start  = [0.05, 0.05, -0.05];
%     target = [0.4, 0.4, -0.4];
% 
% 
%     Tt   = 5;
%     Te   = 1;
%     ThetaMax = 0.1;
%     course.perturbSize = 0.1;

elseif coursenum == 2
    % The course for the second part
    constraints.rect.bot = [0.00, 0.05;
                            0.25, 0.30;
                            0.50, 0.05;
                            0.25, -0.20];
    constraints.rect.h=-0.4;

    ellipse.a  = 0.15;
    ellipse.b  = 0.15;
    ellipse.h  = -0.35;
    ellipse.xc = 0.25;
    ellipse.yc = 0.05;
    
    ellipse.a  = 0.3;
    ellipse.b  = 0.3;
    % ellipse.h  = -0.3;
    ellipse.h  = -0.4;
    ellipse.xc = 0.25;
    ellipse.yc = -0.23;
    constraints.ellipses{1} = ellipse;
    % 
    ellipse.a  = 0.3;
    ellipse.b  = 0.3;
    % ellipse.h  = -0.3;
    ellipse.h  = -0.4;
    ellipse.xc = 0.3;
    ellipse.yc = 0.38;
    % ellipse.yc = 0.42;
    constraints.ellipses{2} = ellipse;

    ellipse.a  = 0.15;
    ellipse.b  = 0.14;
    % ellipse.h  = -0.3;
    ellipse.h  = -0.4;
    ellipse.xc = 0.12;
    ellipse.yc = 0.2;
    % ellipse.yc = 0.24;
    constraints.ellipses{3} = ellipse;

    ellipse.a  = 0.005;
    ellipse.b  = 0.005;
    % ellipse.h  = -0.35;
    ellipse.h  = -0.4;
    ellipse.xc = 0.4;
    ellipse.yc = 0.075;
    constraints.ellipses{4} = ellipse;

    switch ellipseSet
        case {'five', 'six'}
            % Only the Optimization Toolbox implementation completes the
            % five-obstacle course in the tested configuration.
            ellipse.a  = 0.005;
            ellipse.b  = 0.005;
            ellipse.h  = -0.4;
            ellipse.xc = 0.42;
            ellipse.yc = 0.05;
            constraints.ellipses{5} = ellipse;

            if strcmp(ellipseSet, 'six')
                % Optimization reaches the target but violates an ellipse
                % constraint in this tested configuration.
                ellipse.a  = 0.15;
                ellipse.b  = 0.15;
                ellipse.h  = -0.15;
                ellipse.xc = 0.25;
                ellipse.yc = 0.075;
                constraints.ellipses{6} = ellipse;
            end

        case 'curved'
            % Separate set: a narrow curved path completed by both toolboxes.
            constraints.ellipses = {};
            ellipse.a  = 0.15;
            ellipse.b  = 0.14;
            ellipse.h  = -0.4;
            ellipse.xc = 0.25;
            ellipse.yc = 0.3;
            constraints.ellipses{1} = ellipse;

            ellipse.a  = 0.15;
            ellipse.b  = 0.14;
            ellipse.h  = -0.4;
            ellipse.xc = 0.25;
            ellipse.yc = 0.019;
            constraints.ellipses{2} = ellipse;

        case 'snake'
            % Separate set: Optimization completes without violations; MPC
            % reaches the target but leaves the box and violates constraints.
            constraints.ellipses = {};
            ellipse.a  = 0.1;
            ellipse.b  = 0.08;
            ellipse.h  = -0.4;
            ellipse.xc = 0.15;
            ellipse.yc = 0.205;
            constraints.ellipses{1} = ellipse;

            ellipse.a  = 0.1;
            ellipse.b  = 0.12;
            ellipse.h  = -0.4;
            ellipse.xc = 0.15;
            ellipse.yc = 0;
            constraints.ellipses{2} = ellipse;

            ellipse.a  = 0.08;
            ellipse.b  = 0.1;
            ellipse.h  = -0.4;
            ellipse.xc = 0.34;
            ellipse.yc = 0.15;
            constraints.ellipses{3} = ellipse;

            ellipse.a  = 0.08;
            ellipse.b  = 0.09;
            ellipse.h  = -0.4;
            ellipse.xc = 0.34;
            ellipse.yc = -0.05;
            constraints.ellipses{4} = ellipse;
    end

    
    start  = [0.05, 0.05, -0.05];
    target = [0.45, 0.05, -0.30];
    
    
    Tt   = 5;
    Te   = 1;
    ThetaMax = 0.2;
    course.perturbSize = 0.1;
    % course.perturbSize = 0;
end

shape.constraints = constraints;

shape.eps_t       = 0.02;
shape.start       = start;
shape.target      = target;
shape.Tt          = Tt;
shape.Te          = Te;
shape.ThetaMax    = ThetaMax;

% The default shape is always considered problem 1
course.prob      = 1;
course.shape     = shape;
course.completed = 0;

% Create the perturbations
rng(15012);
randPerturb = @() ( ( rand()-0.5 ) * course.perturbSize ) + 1;

course.perturb.IxxVal        = randPerturb();
course.perturb.IyyVal        = randPerturb();
course.perturb.IzzVal        = randPerturb();
course.perturb.kVal          = randPerturb();
course.perturb.lVal          = randPerturb();
course.perturb.mVal          = randPerturb();
course.perturb.bVal          = randPerturb();
course.perturb.omegaMax2Val  = randPerturb();

fig = plotCourse( course, 'Default course ', dis );
end
