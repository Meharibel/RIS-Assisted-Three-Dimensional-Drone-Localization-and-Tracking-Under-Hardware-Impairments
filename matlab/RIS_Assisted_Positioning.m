function results = RIS_Assisted_Positioning(executionMode)
%RIS_ASSISTED_POSITIONING Run or reproduce the RIS positioning experiments.
%
% RIS_Assisted_Positioning("archive") regenerates the paper-style plots
% from the author-saved MATLAB workspaces and adds EKF tracking.
%
% RIS_Assisted_Positioning("simulate") reruns the independent parameter
% sweeps. This mode is computationally intensive because it preserves the
% exhaustive azimuth/elevation search and unseeded random signal/noise.

if nargin == 0
    executionMode = "archive";
end

matlabFolder = fileparts(mfilename('fullpath'));
repositoryRoot = fileparts(matlabFolder);
trajectoryData = load(fullfile(matlabFolder,'Drone_Trajectory.mat'), ...
    'Drone_Trajectory');
parameters = ris_default_parameters();

switch lower(string(executionMode))
    case "archive"
        results = load_ris_publication_results(repositoryRoot);
    case "simulate"
        results = run_parameter_sweeps( ...
            trajectoryData.Drone_Trajectory,parameters);
        outputFolder = fullfile(repositoryRoot,'data','generated');
        if ~isfolder(outputFolder)
            mkdir(outputFolder);
        end
        save(fullfile(outputFolder,'RIS_parameter_sweeps.mat'), ...
            'results','parameters','-v7.3');
    otherwise
        error('RIS_Assisted_Positioning:UnknownMode', ...
            'Use executionMode "archive" or "simulate".');
end

results.tracking.withoutPN = run_ris_ekf( ...
    results.phaseNoise.X_s(:,:,1));
pnFourIndex = find(results.phaseNoise.values == 4,1);
results.tracking.withPN4 = run_ris_ekf( ...
    results.phaseNoise.X_s(:,:,pnFourIndex));

plot_ris_publication_results(results,parameters,repositoryRoot);
end

function results = run_parameter_sweeps(Drone_Trajectory,parameters)
% Each experiment varies one quantity while retaining the paper baseline.
experiments = {
    'beamSweeping', 'beamStepDeg', [1,2,3]
    'risElements', 'risSide', [8,10,12,20]
    'downTilt', 'downTiltDeg', [0,5,10]
    'phaseNoise', 'phaseNoiseDeg', [0,2,4,6]
    'interSiteDistance', 'isdMeters', [60,100,140]
};

results = struct();
for experimentIndex = 1:size(experiments,1)
    resultName = experiments{experimentIndex,1};
    parameterName = experiments{experimentIndex,2};
    values = experiments{experimentIndex,3};
    cases = repmat(struct(),1,numel(values));

    for valueIndex = 1:numel(values)
        scenario = parameters;
        scenario.(parameterName) = values(valueIndex);
        fprintf('Running %s = %g\n',parameterName,values(valueIndex));
        cases(valueIndex) = simulate_ris_case( ...
            Drone_Trajectory,scenario);
    end

    results.(resultName) = combine_cases(cases,values);
end
end

function combined = combine_cases(cases,values)
combined.values = values;
combined.X_s = cat(3,cases.X_s);
combined.bestPhi_s = cat(3,cases.bestPhi_s);
combined.bestTheta_s = cat(3,cases.bestTheta_s);
combined.az_RD_s = cat(3,cases.az_RD_s);
combined.el_RD_s = cat(3,cases.el_RD_s);
combined.RIS_LO_s = cat(3,cases.RIS_LO);
combined.Drone_Trajectory = cases(1).Drone_Trajectory;
end
