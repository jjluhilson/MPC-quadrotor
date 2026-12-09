function results = runCoursework(partNum, method, varargin)
%RUNCOURSEWORK Simulate one of the retained quadrotor coursework controllers.
%   RESULTS = RUNCOURSEWORK(1, 'mpc')
%   RESULTS = RUNCOURSEWORK(1, 'optimization')
%   RESULTS = RUNCOURSEWORK(1, 'optimization-fixed')
%   RESULTS = RUNCOURSEWORK(2, 'mpc')
%   RESULTS = RUNCOURSEWORK(2, 'optimization')
%
%   Name/value options:
%     'ShowPlots'         - Display the coursework analysis plots (true).
%     'PerturbParameters' - Apply the saved course's plant perturbations.
%                           Defaults to false for Part 1, true for Part 2.
%     'EllipseSet'        - Part 2 obstacles: 'default' (four), 'five', 'six',
%                           'curved' (two), or 'snake' (four).
%     'Course'            - Supply a course struct instead of defaultCourse.
%
%   Combined submission files are extracted into a fresh results directory.
%   Their function names and controller calculations are preserved. The
%   simulation loop follows the original testMyDesign_Nonlinear.m harness
%   by Lucian Nita and Ian McInerney (revision 2024.01).

    if nargin < 1
        partNum = 2;
    end
    if nargin < 2
        method = 'optimization';
    end
    validateattributes(partNum, {'numeric'}, {'scalar', 'integer', '>=', 1, '<=', 2});
    method = validatestring(method, {'mpc', 'optimization', 'optimization-fixed'});
    if partNum == 2 && strcmp(method, 'optimization-fixed')
        error('Coursework:UnsupportedController', ...
            'The optimization-fixed alternative is available only for Part 1.');
    end

    parser = inputParser;
    addParameter(parser, 'ShowPlots', true, @(x) islogical(x) && isscalar(x));
    addParameter(parser, 'PerturbParameters', partNum == 2, @(x) islogical(x) && isscalar(x));
    addParameter(parser, 'EllipseSet', 'default', @(x) ischar(x) || (isstring(x) && isscalar(x)));
    addParameter(parser, 'Course', [], @(x) isempty(x) || (isstruct(x) && isscalar(x)));
    parse(parser, varargin{:});
    settings = parser.Results;
    ellipseSet = validatestring(settings.EllipseSet, {'default', 'five', 'six', 'curved', 'snake'});
    if partNum == 1 && ~strcmp(ellipseSet, 'default')
        error('Coursework:UnsupportedEllipseSet', 'EllipseSet is available only for Part 2.');
    end
    if ~isempty(settings.Course) && ~strcmp(ellipseSet, 'default')
        error('Coursework:ConflictingCourseOptions', 'Use either EllipseSet or Course to select the course.');
    end

    if exist('fmincon', 'file') == 0
        error('Coursework:MissingToolbox', 'Optimization Toolbox is required.');
    end
    if strcmp(method, 'mpc') && exist('nlmpc', 'file') == 0
        error('Coursework:MissingToolbox', 'Model Predictive Control Toolbox is required for mpc.');
    end

    repoRoot = fileparts(mfilename('fullpath'));
    coreDirectory = fullfile(repoRoot, 'Core');
    switch method
        case 'mpc'
            sourceName = 'mpc_toolbox.m';
        case 'optimization'
            sourceName = 'optimization_toolbox.m';
        case 'optimization-fixed'
            sourceName = 'optimization_toolbox_fixed.m';
    end
    sourceFile = fullfile(repoRoot, 'controllers', sprintf('part%d', partNum), sourceName);

    outputRoot = fullfile(repoRoot, 'results', sprintf('part%d-%s', partNum, method));
    if ~isfolder(outputRoot)
        mkdir(outputRoot);
    end
    runDirectory = tempname(outputRoot);
    functionsDirectory = fullfile(runDirectory, 'functions');
    mkdir(functionsDirectory);

    originalFolder = pwd;
    originalPath = path;
    originalRng = rng;
    sessionCleanup = onCleanup(@() restoreSession(originalFolder, ...
        originalPath, originalRng, functionsDirectory)); %#ok<NASGU>
    addpath(coreDirectory, fullfile(coreDirectory, 'Model'), ...
        fullfile(coreDirectory, 'HelperFunctions'));
    copyfile(sourceFile, fullfile(runDirectory, 'controller_source.m'));

    % The supplied extractor writes into pwd. Never extract into source folders.
    cd(functionsDirectory);
    [~, functionNames] = extractFunctions(sourceFile, 0);
    clear(functionNames{:});
    addpath(functionsDirectory, '-begin');
    % Keep the original framework working directory for the supplied P-code.
    cd(coreDirectory);
    rehash;
    assert(strcmp(which('mySetup'), fullfile(functionsDirectory, 'mySetup.m')), ...
        'Coursework:ControllerPath', 'Another mySetup function is shadowing the selected controller.');
    assert(strcmp(which('myMPController'), fullfile(functionsDirectory, 'myMPController.m')), ...
        'Coursework:ControllerPath', 'Another myMPController function is shadowing the selected controller.');

    if isempty(settings.Course)
        [testCourse, courseFigure] = defaultCourse(0, partNum, ellipseSet);
        close(courseFigure);
    else
        testCourse = settings.Course;
        ellipseSet = 'custom';
    end
    nominal = load(fullfile(coreDirectory, 'Model', 'UAV_NominalParameters.mat'));
    parameterNames = {'IxxVal', 'IyyVal', 'IzzVal', 'kVal', ...
        'lVal', 'mVal', 'bVal', 'omegaMax2Val'};
    for i = 1:numel(parameterNames)
        name = parameterNames{i};
        if ~settings.PerturbParameters
            testCourse.perturb.(name) = 1;
        end
        UAVParams.(name) = testCourse.perturb.(name) * nominal.(name);
    end
    if ~settings.PerturbParameters
        testCourse.perturbSize = 0;
    end

    fprintf('Running Part %d / %s. Output: %s\n', partNum, method, runDirectory);
    setupClock = tic;
    param = mySetup(testCourse.shape);
    setupTime = toc(setupClock);
    validateattributes(param.Ts, {'double'}, {'scalar', 'finite', '>=', 0.01, '<=', 1});
    Ts = param.Ts;
    finalTime = testCourse.shape.Tt + testCourse.shape.Te;
    tstep = 0.001;
    odeOpts = odeset('RelTol', 1e-3, 'MaxStep', tstep);

    % Preserve the original simulator's 13-element initial-condition vector.
    x = [testCourse.shape.start, zeros(1, 10)];
    y = x(1:12)';
    time = 0;
    states = x;
    inputs = [];
    appliedInputs = [];
    controllerTimes = [];

    % Preserve the original full-sample loop, including its final interval.
    for t = 0:Ts:finalTime
        controllerClock = tic;
        u = myMPController(param, y);
        controllerTimes(end+1, 1) = toc(controllerClock); %#ok<AGROW>
        validateattributes(u, {'double'}, {'size', [4, 1], 'finite'});
        usat = min(max(u, 0), 1);
        model = @(tt, state) UAV_nl_model(usat, state, UAVParams);
        [tt, x] = ode23t(model, t:tstep:t + Ts, x(end, :), odeOpts);
        y = x(end, 1:12)';
        time = [time; tt(2:end)]; %#ok<AGROW>
        states = [states; x(2:end, :)]; %#ok<AGROW>
        inputs = [inputs; repmat(u', numel(tt)-1, 1)]; %#ok<AGROW>
        appliedInputs = [appliedInputs; repmat(usat', numel(tt)-1, 1)]; %#ok<AGROW>
    end

    compTime.setup = setupTime;
    compTime.MPC = controllerTimes;
    results.part = partNum;
    results.method = method;
    results.ellipseSet = ellipseSet;
    results.controllerSource = sourceFile;
    results.outputDirectory = runDirectory;
    results.course = testCourse;
    results.param = param;
    results.UAVParams = UAVParams;
    results.time = time;
    results.states = states;
    results.inputs = inputs;
    results.appliedInputs = appliedInputs;
    results.compTime = compTime;
    results.matlabVersion = version;
    results.toolboxes = ver;
    results.summary = '';
    resultsFile = fullfile(runDirectory, 'results.mat');
    % Preserve raw trajectories even if the opaque analysis helper fails.
    save(resultsFile, 'results');
    fprintf('Saved trajectories to %s\n', resultsFile);
    [~, ~, ~, summaryText] = analyzeCourse([], time, states, inputs, ...
        compTime, Ts, testCourse, double(settings.ShowPlots));
    results.summary = summaryText;
    save(resultsFile, 'results');
    fprintf('%s\n', summaryText);

end

function restoreSession(originalFolder, originalPath, originalRng, functionsDirectory)
    % Read this run's generated files even if extraction failed partway through.
    functionFiles = dir(fullfile(functionsDirectory, '*.m'));
    for i = 1:numel(functionFiles)
        [~, functionName] = fileparts(functionFiles(i).name);
        clear(functionName);
    end
    cd(originalFolder);
    path(originalPath);
    rng(originalRng);
end
