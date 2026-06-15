function results = load_ris_publication_results(repositoryRoot)
%LOAD_RIS_PUBLICATION_RESULTS Load the author-saved sweep workspaces.

sourceFolder = fullfile(repositoryRoot,'results','source','mat');
finalFolder = fullfile(repositoryRoot,'data','publication-workspaces');

sweeping = load(fullfile(sourceFolder,'Sweeping.mat'));
elements = load(fullfile(finalFolder,'NumberOfElements_4cases.mat'));
tilt = load(fullfile(sourceFolder,'BeamTilts.mat'));
phaseNoise = load(fullfile(finalFolder,'PN_RIS_4cases.mat'));
isd = load(fullfile(sourceFolder,'ISD.mat'));

% The saved sweeping cases are 3, 2, and 1 degree. Store them as 1, 2, 3.
results.beamSweeping = package_workspace(sweeping,[1,2,3],[3,2,1]);
results.risElements = package_workspace(elements,[8,10,12,20],1:4);
results.downTilt = package_workspace(tilt,[0,5,10],1:3);
results.phaseNoise = package_workspace(phaseNoise,[0,2,4,6],1:4);
results.interSiteDistance = package_workspace(isd,[60,100,140],1:3);
end

function result = package_workspace(workspace,values,caseOrder)
result.values = values;
result.X_s = workspace.X_s(:,:,caseOrder);
result.bestPhi_s = workspace.bestPhi_s(:,:,caseOrder);
result.bestTheta_s = workspace.bestTheta_s(:,:,caseOrder);
result.az_RD_s = repeat_angles(workspace.az_RD_s,numel(caseOrder));
result.el_RD_s = repeat_angles(workspace.el_RD_s,numel(caseOrder));
result.Drone_Trajectory = workspace.Drone_Trajectory;

if isfield(workspace,'RIS_LO_s')
    result.RIS_LO_s = workspace.RIS_LO_s(:,:,caseOrder);
else
    result.RIS_LO_s = repmat(workspace.RIS_LO,1,1,numel(caseOrder));
end
end

function angles = repeat_angles(angles,numCases)
if ndims(angles) < 3 || size(angles,3) == 1
    angles = repmat(angles,1,1,numCases);
end
end
