function result = simulate_ris_case(Drone_Trajectory,parameters)
%SIMULATE_RIS_CASE Preserve the supplied RIS beam-sweeping model.

N = parameters.Nx*parameters.Ny;
lambda = parameters.c/parameters.fc;
dx = 0.5*lambda;
dy = dx;
pn = parameters.k*parameters.T*parameters.BW;
pn = 10^(parameters.NF/10)*pn;
Mx = parameters.risSide;
My = parameters.risSide;
PN = parameters.phaseNoiseDeg*pi/180;
RIS_LO = make_ris_locations(parameters);
numRIS = size(RIS_LO,1);
numPositions = size(Drone_Trajectory,1);

bestPhi_s = zeros(numRIS,numPositions);
bestTheta_s = zeros(numRIS,numPositions);
az_RD_s = zeros(numRIS,numPositions);
el_RD_s = zeros(numRIS,numPositions);
snrdB_s = zeros(numPositions,numRIS);
S = 1/sqrt(2)*(randn(N,parameters.Nsampling) + ...
    1i*randn(N,parameters.Nsampling));

phiValues = 0:parameters.beamStepDeg:360;
thetaValues = 0:parameters.beamStepDeg:90;

for idx = 1:numRIS
    [az_BR,el_BR] = calculate_angles(parameters.BS_LO,RIS_LO(idx,:));
    G = bs_ris(Mx,My,az_BR,el_BR,lambda,dx);
    azimuth = 90*pi/180;
    elevation = -parameters.downTiltDeg*pi/180;
    azimuthValues = linspace(0,2*pi,250);
    elevationValues = linspace(0,pi/2,250);
    [azimuth_grid,elevation_grid] = meshgrid( ...
        azimuthValues,elevationValues);
    pattern = exp(-0.46*(azimuth_grid-azimuth).^2 - ...
        2.2*(elevation_grid-elevation).^2);
    [~,az_idx] = min(abs(azimuthValues-az_BR));
    [~,el_idx] = min(abs(elevationValues-el_BR));
    G_S = pattern(az_idx,el_idx);

    for jj = 1:numPositions
        Drone_LOC = Drone_Trajectory(jj,1:3);
        [az_RD,el_RD] = calculate_angles(RIS_LO(idx,:),Drone_LOC);
        az_RD_s(idx,jj) = az_RD;
        el_RD_s(idx,jj) = el_RD;
        d_ris1_rx = norm(RIS_LO(idx,:)-Drone_LOC);
        L_Rd = exp(-1i*2*pi*d_ris1_rx/lambda);

        P_rx_W = parameters.Pt*10^(parameters.Gt/10)* ...
            10^(parameters.Gr/10)*(lambda/(4*pi*d_ris1_rx))^2;
        P_rx_dBm = 10*log10(P_rx_W);
        P_noise_dBm = 10*log10(pn);
        snrdB = P_rx_dBm-P_noise_dBm;
        snrdB_s(jj,idx) = snrdB;

        bestSignalPower = 0;
        bestPhi = 1;
        bestTheta = 1;
        for phi = phiValues
            for theta = thetaValues
                Phi = compute_phase_shift_matrix(Mx,My,phi,theta, ...
                    lambda,dx,dy,PN);
                H = ris_receiver(Mx,My,az_RD,el_RD,lambda,dx);
                Noise = 10^(-snrdB/10)/sqrt(2)* ...
                    (randn(1,parameters.Nsampling) + ...
                    1i*randn(1,parameters.Nsampling));
                G_sec = 10^(16/20)*G_S*G;
                H_all = L_Rd*H'*Phi*G_sec;
                Received = H_all*S+Noise;
                SignalPower = norm(Received)^2;
                if SignalPower > bestSignalPower
                    bestSignalPower = SignalPower;
                    bestPhi = phi;
                    bestTheta = theta;
                end
            end
        end
        bestPhi_s(idx,jj) = bestPhi;
        bestTheta_s(idx,jj) = bestTheta;
    end
end

X_s = localize_from_rays(RIS_LO,bestPhi_s,bestTheta_s);
result.Drone_Trajectory = Drone_Trajectory;
result.RIS_LO = RIS_LO;
result.bestPhi_s = bestPhi_s;
result.bestTheta_s = bestTheta_s;
result.az_RD_s = az_RD_s;
result.el_RD_s = el_RD_s;
result.snrdB_s = snrdB_s;
result.X_s = X_s;
end

function RIS_LO = make_ris_locations(parameters)
offsets = ((0:parameters.numRIS-1) - ...
    (parameters.numRIS-1)/2)*parameters.isdMeters;
RIS_LO = [parameters.risCenter(1)+offsets(:), ...
    repmat(parameters.risCenter(2:3),parameters.numRIS,1)];
end

function X_s = localize_from_rays(RIS_LO,bestPhi_s,bestTheta_s)
numPositions = size(bestPhi_s,2);
numRIS = size(RIS_LO,1);
if numRIS < 2
    error('simulate_ris_case:InsufficientRIS', ...
        'At least two RIS units are required for 3D ray intersection.');
end

X_s = zeros(numPositions,3);
for jj = 1:numPositions
    A = zeros(numRIS,3);
    B = RIS_LO;
    for risIndex = 1:numRIS
        azimuth = bestPhi_s(risIndex,jj)*pi/180;
        elevation = bestTheta_s(risIndex,jj)*pi/180;
        direction = [cos(elevation)*cos(azimuth), ...
            cos(elevation)*sin(azimuth),sin(elevation)];
        direction = direction/norm(direction);
        A(risIndex,:) = RIS_LO(risIndex,:)+20*direction;
    end
    X_s(jj,:) = lineXline(A,B);
end
end

function [azimuth,elevation] = calculate_angles(from,to)
vector = to-from;
azimuth = atan2(vector(2),vector(1));
if azimuth < 0
    azimuth = azimuth+2*pi;
end
elevation = atan2(vector(3),sqrt(vector(1)^2+vector(2)^2));
end

function G = bs_ris(Mx,My,az_BR,el_BR,lambda,d)
kx = (2*pi/lambda)*sin(el_BR)*cos(az_BR);
ky = (2*pi/lambda)*sin(el_BR)*sin(az_BR);
[MX,MY] = meshgrid((0:Mx-1)*d,(0:My-1)*d);
phase_shifts = exp(-1i*(kx*MX+ky*MY));
G = reshape(phase_shifts,Mx*My,1);
end

function H = ris_receiver(Mx,My,az_RD,el_RD,lambda,d)
kx = (2*pi/lambda)*sin(el_RD)*cos(az_RD);
ky = (2*pi/lambda)*sin(el_RD)*sin(az_RD);
[MX,MY] = meshgrid((0:Mx-1)*d,(0:My-1)*d);
phase_shifts = exp(-1i*(kx*MX+ky*MY));
H = reshape(phase_shifts,Mx*My,1);
end

function Phi = compute_phase_shift_matrix( ...
    Mx,My,phi,theta,lambda,dx,dy,PN)
kx = (2*pi/lambda)*sind(theta)*cosd(phi);
ky = (2*pi/lambda)*sind(theta)*sind(phi);
[MX,MY] = meshgrid((0:Mx-1)*dx,(0:My-1)*dy);

% Preserve the supplied phase-noise expression while following Mx-by-My.
phase_noise = PN*2*rand(My,Mx)-1;
phase_shifts = exp(-1i*(kx*MX+ky*MY+phase_noise));
Phi = diag(reshape(phase_shifts,[],1));
end
