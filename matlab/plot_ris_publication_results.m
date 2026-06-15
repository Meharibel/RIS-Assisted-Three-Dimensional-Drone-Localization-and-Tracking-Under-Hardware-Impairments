function plot_ris_publication_results(results,parameters,repositoryRoot)
%PLOT_RIS_PUBLICATION_RESULTS Generate the requested paper-style figures.

outputFolder = fullfile(repositoryRoot,'results','generated-from-code');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

plot_radiation_contours(parameters,outputFolder);
plot_sweeping_pdfs(repositoryRoot,outputFolder);
plot_aod_boxplots(repositoryRoot,outputFolder);
plot_single_sweep_cdf(results.beamSweeping,[3,2,1], ...
    {'Sweeping =3^{\circ}','Sweeping =2^{\circ}', ...
    'Sweeping =1^{\circ}'}, ...
    [0,0.75,0;0,0,0;1,0,0], ...
    'Figure_10_Beam_Sweeping_ECDF',outputFolder);
plot_impairment_cdfs(results,outputFolder);
plot_ekf_tracking(results,outputFolder);
end

function plot_radiation_contours(parameters,outputFolder)
tiltValues = [0,5,10];
azimuth = linspace(-3,3,250);
elevation = linspace(-1.5,1.5,250);
[azimuthGrid,elevationGrid] = meshgrid(azimuth,elevation);
beamAzimuth = 90*pi/180;
figureHandle = figure('Color','w','Position',[100,100,1200,360]);
layout = tiledlayout(1,3,'TileSpacing','compact','Padding','compact');

for tiltIndex = 1:numel(tiltValues)
    nexttile;
    beamElevation = -tiltValues(tiltIndex)*pi/180;
    pattern = exp(-0.46*(azimuthGrid-beamAzimuth).^2 - ...
        2.2*(elevationGrid-beamElevation).^2);
    contourf(azimuthGrid,elevationGrid,pattern,9, ...
        'LineColor','none');
    colorbar;
    clim([0,0.9]);
    xlabel('Azimuth (radian)');
    ylabel('Elevation (radian)');
    title(sprintf('(%c) Down-tilt = %d^{\\circ}', ...
        char('a'+tiltIndex-1),tiltValues(tiltIndex)));
    grid on;
    box on;
    set(gca,'FontName','Times New Roman','FontSize',10);
end

title(layout,sprintf(['BS radiation pattern toward the RIS, ' ...
    'N_x=%d, N_y=%d'],parameters.Nx,parameters.Ny), ...
    'FontName','Times New Roman');
export_figure(figureHandle,outputFolder, ...
    'Figure_04_Radiation_Contours');
end

function plot_sweeping_pdfs(repositoryRoot,outputFolder)
sourceFolder = fullfile(repositoryRoot,'results','source','final-fig');
sourceFiles = {'az_sweeping_pdf.fig','el_sweeping_pdf.fig'};
figureHandle = figure('Color','w','Position',[100,100,720,820]);
layout = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

for plotIndex = 1:2
    destinationAxes = nexttile;
    sourceFigure = openfig(fullfile(sourceFolder, ...
        sourceFiles{plotIndex}),'invisible');
    sourceAxes = findobj(sourceFigure,'Type','axes');
    copy_axes_contents(sourceAxes,destinationAxes);
    legend(destinationAxes, ...
        {'Sweeping step angle =1^{\circ}', ...
        'Sweeping step angle =2^{\circ}', ...
        'Sweeping step angle =3^{\circ}'}, ...
        'Location','northeast');
    close(sourceFigure);
end

title(layout,'Impact of beam-sweeping increments on AOD estimation');
export_figure(figureHandle,outputFolder, ...
    'Figure_05_Sweeping_AOD_PDF');
end

function plot_aod_boxplots(repositoryRoot,outputFolder)
sourceFolder = fullfile(repositoryRoot,'results','source','fig');
sourceFiles = {'az_box.fig','el_box.fig'};
figureHandle = figure('Color','w','Position',[100,100,700,820]);
layout = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

for plotIndex = 1:2
    destinationAxes = nexttile;
    sourceFigure = openfig(fullfile(sourceFolder, ...
        sourceFiles{plotIndex}),'invisible');
    sourceAxes = findobj(sourceFigure,'Type','axes');
    copy_axes_contents(sourceAxes,destinationAxes);
    close(sourceFigure);
end

title(layout,'AOD estimation accuracy without impairments');
export_figure(figureHandle,outputFolder, ...
    'Figure_08_AOD_Boxplots');
end

function plot_impairment_cdfs(results,outputFolder)
figureHandle = figure('Color','w','Position',[100,100,1100,780]);
layout = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');

nexttile;
plot_sweep_axes(results.risElements,1:4, ...
    {'M=8x8','M=10x10','M=12x12','M=20x20'}, ...
    [0,0.75,0;0,0,0;1,0,0;0,0,1]);
title('(a) Number of RIS elements');

nexttile;
plot_sweep_axes(results.downTilt,1:3, ...
    {'Tilt=0^{\circ}','Tilt=5^{\circ}','Tilt=10^{\circ}'}, ...
    [0,0.75,0;0,0,0;1,0,0]);
title('(b) BS antenna down-tilt');

nexttile;
plot_sweep_axes(results.phaseNoise,1:4, ...
    {'Without PN','PN=2^{\circ}','PN=4^{\circ}','PN=6^{\circ}'}, ...
    [0,0.75,0;0,0,0;1,0,0;0,0,1]);
title('(c) RIS phase noise');

nexttile;
plot_sweep_axes(results.interSiteDistance,1:3, ...
    {'ISD=60m','ISD=100m','ISD=140m'}, ...
    [0,0.75,0;0,0,0;1,0,0]);
title('(d) RIS inter-site distance');

title(layout,'Impact of RIS configuration and hardware impairments');
export_figure(figureHandle,outputFolder, ...
    'Figures_11_12_RIS_Impairment_ECDFs');
end

function plot_ekf_tracking(results,outputFolder)
truth = results.phaseNoise.Drone_Trajectory;
positionWithoutPN = results.phaseNoise.X_s(:,:,1);
pnFourIndex = find(results.phaseNoise.values == 4,1);
positionWithPN = results.phaseNoise.X_s(:,:,pnFourIndex);
trackingWithoutPN = results.tracking.withoutPN(1:3,:)';
trackingWithPN = results.tracking.withPN4(1:3,:)';

figureHandle = figure('Color','w','Position',[100,100,850,900]);
layout = tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot3(truth(:,1),truth(:,2),truth(:,3),'Color',[0.2,0.6,0.9]);
hold on;
plot3(positionWithoutPN(:,1),positionWithoutPN(:,2), ...
    positionWithoutPN(:,3),'--k');
plot3(trackingWithoutPN(:,1),trackingWithoutPN(:,2), ...
    trackingWithoutPN(:,3),'Color',[0,0.6,0]);
plot3(positionWithPN(:,1),positionWithPN(:,2), ...
    positionWithPN(:,3),'--','Color',[0.9,0.4,0.9]);
plot3(trackingWithPN(:,1),trackingWithPN(:,2), ...
    trackingWithPN(:,3),'r');
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
legend({'True trajectory','Positioning without PN', ...
    'Tracking without PN','Positioning with PN=4^{\circ}', ...
    'Tracking with PN=4^{\circ}'},'Location','northwest');
grid on;
box on;
view(3);
set(gca,'FontName','Times New Roman','FontSize',10);

cdfAxes = nexttile;
plot_tracking_cdfs(cdfAxes,truth,positionWithoutPN, ...
    trackingWithoutPN,positionWithPN,trackingWithPN);
xlabel(cdfAxes,'3D error [m]');
ylabel(cdfAxes,'ECDF');
legend(cdfAxes,{'Positioning without PN','Tracking without PN', ...
    'Positioning with PN=4^{\circ}','Tracking with PN=4^{\circ}'}, ...
    'Location','southeast');
grid(cdfAxes,'on');
box(cdfAxes,'on');
set(cdfAxes,'FontName','Times New Roman','FontSize',10);

drawnow;
position = cdfAxes.Position;
insetAxes = axes(figureHandle,'Position', ...
    [position(1)+0.42*position(3),position(2)+0.40*position(4), ...
    0.50*position(3),0.48*position(4)]);
plot_tracking_cdfs(insetAxes,truth,positionWithoutPN, ...
    trackingWithoutPN,positionWithPN,trackingWithPN);
xlim(insetAxes,[1,3]);
ylim(insetAxes,[0.35,0.82]);
grid(insetAxes,'on');
box(insetAxes,'on');
set(insetAxes,'FontName','Times New Roman','FontSize',8);

title(layout,'3D positioning and EKF tracking with RIS phase noise');
export_figure(figureHandle,outputFolder, ...
    'Figure_13_Positioning_and_EKF_Tracking');
end

function plot_tracking_cdfs(targetAxes,truth,positionWithoutPN, ...
    trackingWithoutPN,positionWithPN,trackingWithPN)
hold(targetAxes,'on');
plot_error_ecdf(targetAxes,truth,positionWithoutPN,'--k');
plot_error_ecdf(targetAxes,truth,trackingWithoutPN,'-',[0,0.6,0]);
plot_error_ecdf(targetAxes,truth,positionWithPN,'--',[0.2,0.2,1]);
plot_error_ecdf(targetAxes,truth,trackingWithPN,'-r');
end

function plot_single_sweep_cdf(sweep,orderedValues,legends,colors, ...
    outputName,outputFolder)
figureHandle = figure('Color','w','Position',[100,100,700,500]);
hold on;
for orderIndex = 1:numel(orderedValues)
    caseIndex = find(sweep.values == orderedValues(orderIndex),1);
    plot_error_ecdf(gca,sweep.Drone_Trajectory, ...
        sweep.X_s(:,:,caseIndex),'-',colors(orderIndex,:));
end
xlabel('3D position error [m]');
ylabel('ECDF');
legend(legends,'Location','southeast');
grid on;
box on;
set(gca,'FontName','Times New Roman','FontSize',11);
export_figure(figureHandle,outputFolder,outputName);
end

function plot_sweep_axes(sweep,caseOrder,legends,colors)
hold on;
for orderIndex = 1:numel(caseOrder)
    plot_error_ecdf(gca,sweep.Drone_Trajectory, ...
        sweep.X_s(:,:,caseOrder(orderIndex)),'-', ...
        colors(orderIndex,:));
end
xlabel('3D position error [m]');
ylabel('ECDF');
legend(legends,'Location','southeast');
grid on;
box on;
set(gca,'FontName','Times New Roman','FontSize',10);
end

function plot_error_ecdf(targetAxes,truth,estimate,lineStyle,color)
errorMagnitude = sqrt(sum((truth-estimate).^2,2));
[cdfValues,errorValues] = ecdf(errorMagnitude);
if nargin < 5
    plot(targetAxes,errorValues,cdfValues,lineStyle,'LineWidth',1.1);
else
    plot(targetAxes,errorValues,cdfValues,lineStyle, ...
        'Color',color,'LineWidth',1.1);
end
end

function copy_axes_contents(sourceAxes,destinationAxes)
copyobj(allchild(sourceAxes),destinationAxes);
destinationAxes.XLim = sourceAxes.XLim;
destinationAxes.YLim = sourceAxes.YLim;
destinationAxes.XTick = sourceAxes.XTick;
destinationAxes.YTick = sourceAxes.YTick;
destinationAxes.XTickLabel = sourceAxes.XTickLabel;
destinationAxes.YTickLabel = sourceAxes.YTickLabel;
destinationAxes.XLabel.String = sourceAxes.XLabel.String;
destinationAxes.YLabel.String = sourceAxes.YLabel.String;
destinationAxes.FontName = 'Times New Roman';
destinationAxes.FontSize = 11;
grid(destinationAxes,'on');
box(destinationAxes,'on');
end

function export_figure(figureHandle,outputFolder,outputName)
savefig(figureHandle,fullfile(outputFolder,[outputName '.fig']));
exportgraphics(figureHandle, ...
    fullfile(outputFolder,[outputName '.png']),'Resolution',180);
exportgraphics(figureHandle, ...
    fullfile(outputFolder,[outputName '.eps']),'ContentType','vector');
close(figureHandle);
end
