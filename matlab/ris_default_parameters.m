function parameters = ris_default_parameters
%RIS_DEFAULT_PARAMETERS Values from the supplied RIS positioning script.

parameters.Nx = 1;
parameters.Ny = 1;
parameters.fc = 3.50e9;
parameters.c = 3e8;
parameters.Pt = 0.001;
parameters.Gt = 1;
parameters.Gr = 1;
parameters.k = 1.38e-23;
parameters.T = 293;
parameters.BW = 40e6;
parameters.NF = 8;
parameters.Nsampling = 20;
parameters.BS_LO = [50,0,3];
parameters.risCenter = [50,100,3];
parameters.numRIS = 2;

% Paper baseline; each main-code sweep replaces only one value.
parameters.risSide = 10;
parameters.downTiltDeg = 0;
parameters.beamStepDeg = 1;
parameters.phaseNoiseDeg = 0;
parameters.isdMeters = 60;
end
