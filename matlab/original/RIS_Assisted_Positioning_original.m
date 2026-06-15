load Drone_Trajectory.mat
% Constants and Parameters
Nx = 1; Ny = 1; % Number of TX antennas
N = Nx * Ny; % Total TX antennas
fc = 3.50e9; c = 3e8; % Carrier frequency and speed of light
lambda = c/fc; % Wavelength
dx = 0.5*lambda; dy = dx;
Pt = 0.001; Gt = 1; Gr =1; % Transmitted power and gains%0.0015;
k = 1.38e-23; T = 293; BW = 40e6; % Boltzmann constant, temperature, bandwidth
NF=8;
pn = k * T * BW; % Noise power
pn=10^(NF/10)*pn;
% Process drone trajectory
% Drone_Trajectory = 10 * [x(1:100,1) + 7, x(1:100,3), 0.1 * x(1:100,2)];
% el=[8 10 12];%Number of elements
el = [0 2 4]*pi/180; %  PN
% el = [0 5 10]*pi/180; % Sectoring Elevation angles and
% el = [0.25 0.5 0.75]; % Spacing of samples
% el = [20 60 100]; % sampls of samples
% el=[0 5 10];% Height of drone n
% el=[30 45 90];% beam sweepng
% el=[0, 10, 20]; ISD

Nsampling=20;
% S = generateSignal(N, Nsampling);
S = 1/sqrt(2) * (randn(1, Nsampling) + 1i * randn(1, Nsampling)); % Signal
for ris = 1:length(el)
    % Nsampling=el(ris);
    % RIS parameters
    dx = 0.5*lambda; dy = dx;
    Mx =10; %el(ris);
    My=10;%el(ris);%el(ris); % Number of RIS elements
    M = Mx * My; % Total number of RIS elements
    RIS_LO = [20, 100, 3; 80, 100, 3]; % RIS locations
    % RIS_LO_s(:,:,ris)=RIS_LO;
    BS_LO = [50, 0, 3]; % Base Station location

    numRIS = size(RIS_LO, 1); % Number of RIS units

    % Main processing loop
    for idx = 1:numRIS
        [az_BR, el_BR] = calculateAngles(BS_LO, RIS_LO(idx, :));%az_BR_S(idx)=az_BR;
        G = BS_RIS(Mx, My, az_BR, el_BR, lambda,dx);
        PN=el(ris);
        azimuth = 90*pi/180; % in radians
        elevation =-el(ris); % in radians

        % Create and calculate antenna pattern
        [azimuth_grid, elevation_grid] = meshgrid(linspace(0, 2*pi, 250), linspace(0, pi/2, 250));
        pattern = exp(-0.46 * (azimuth_grid - azimuth).^2 - 2.2 * (elevation_grid - elevation).^2);
        [minval1, az_idx] = min(abs(linspace(0, 2*pi, 250) - az_BR));
        [minval2, el_idx] = min(abs(linspace(0, pi/2, 250) - el_BR));
        G_S = pattern(az_idx, el_idx);

        for jj = 1:100
            % S = 1/sqrt(2) * (randn(N, Nsampling) + 1i * randn(N, Nsampling)); % Signal
            Drone_LOC= [Drone_Trajectory(jj,1),Drone_Trajectory(jj,2),Drone_Trajectory(jj,3)];
              % Drone locationaz_RD:
            [az_RD, el_RD] = calculateAngles_RD(RIS_LO(idx, :), Drone_LOC); az_RD_s(idx,jj)=az_RD;
            el_RD_s(idx,jj)=el_RD;
            d_tx_ris1 = norm(BS_LO - RIS_LO(idx, :));
            d_ris1_rx = norm(RIS_LO(idx, :) - Drone_LOC);
            L_Rd =exp(-1i*2*pi*d_ris1_rx/lambda); %(c/(4*pi*d_ris1_rx*fc))^2;

            % Calculate received power P_rx in Watts
            P_rx_W = Pt*10^(Gt/10)*10^(Gr/10)*(lambda/(4*pi*d_ris1_rx))^2;
            % Convert received power back to dBm
            P_rx_dBm = 10*log10(P_rx_W);
            % Convert noise power to dBm
            P_noise_dBm = 10*log10(pn);
            % Calculate SNR in dB
            snrdB = P_rx_dBm - P_noise_dBm;snrdB_s(jj,idx)=snrdB;
            %% Beam sweeping
            bestSignalPower = 0;
            bestPhi = 1;
            bestTheta = 1;
            for phi = linspace(0, 360, 180)%linspace(0, 350, 200)%350
                for theta = linspace(0, 90, 45)%linspace(0, 90, 22.5)%90
                    % Calculate the phase shift matrix for the given azimuth and elevation
                    Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy,PN);
                    H = RIS_Receiver(Mx, My, az_RD, el_RD,lambda,dx);
                    Noise = 10^(-snrdB / 10) * 1 / sqrt(2) * (randn(1, Nsampling) + 1i * randn(1, Nsampling));
                    G_sec =10^(16 / 20) * G_S * G;
                    H_all =L_Rd*H'*Phi*G_sec;
                    Received = H_all*S+ Noise;
                    SignalPower = norm(Received)^2;
                    if SignalPower > bestSignalPower
                        bestSignalPower = SignalPower;
                        bestPhi = phi;
                        bestTheta = theta;
                    end
                end
            end

            % Store the best azimuth and elevation for this RIS
            bestAngles(idx, :) = [bestPhi, bestTheta];
            bestPhi_s(idx,jj,ris)=bestPhi;
            bestTheta_s(idx,jj,ris)=bestTheta;
            % save('BestAODs.mat', 'bestAngles');
        end
    end
end


function [azimuth, elevation] = calculateAngles(from, to)
vec = to - from;
% hypotenuse = norm(vec);
azimuth = atan2(vec(2), vec(1));
% Ensure azimuth is between 0 and 360 degrees
if azimuth < 0
    azimuth = azimuth + 2*pi;
end
elevation = atan2(vec(3), sqrt(vec(1).^2+vec(2).^2));
end
function [azimuth, elevation] =  calculateAngles_RD(RIS_LO,Drone_LOC)
vec = Drone_LOC - RIS_LO;
azimuth = atan2(vec(2), vec(1));
if azimuth < 0
    azimuth = azimuth + 2*pi;
end
elevation = atan2(vec(3), sqrt(vec(1).^2+vec(2).^2));
end

function G = BS_RIS(Mx, My,az_BR, el_BR,lambda,d)
kx = (2 * pi / lambda) * sin(el_BR) * cos(az_BR);
ky = (2 * pi / lambda) * sin(el_BR) * sin(az_BR);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * d, my * d);
phase_shifts = exp(-1i * (kx * MX + ky * MY));
G = reshape(phase_shifts, Mx*My, 1);

end

function H = RIS_Receiver(Mx, My, az_RD, el_RD,lambda,d)
kx = (2 * pi / lambda) * sin(el_RD) * cos(az_RD);
ky = (2 * pi / lambda) * sin(el_RD) * sin(az_RD);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * d, my * d);
% Apply phase shifts with phase noise
phase_shifts = exp(-1i * (kx * MX + ky * MY ));%+ phase_noise
H = reshape(phase_shifts, Mx*My, 1);
end
% Compute phase shift matrix for given azimuth and elevation
function Phi = computePhaseShiftMatrix(Mx, My, phi, theta, lambda, dx, dy,PN)
kx = (2 * pi / lambda) * sind(theta) * cosd(phi);
ky = (2 * pi / lambda) * sind(theta) * sind(phi);
mx = 0:Mx-1;
my = 0:My-1;
[MX, MY] = meshgrid(mx * dx, my * dy);
phase_noise =PN *(2)*rand(10,10)-1;% randn(Mx, My);%(2).
% Apply phase shifts with phase noise
phase_shifts = exp(-1i * (kx * MX + ky * MY + phase_noise));
% phase_shifts = exp(-1i * (kx * MX + ky * MY));
Phi = diag(reshape(phase_shifts, [], 1));
end

