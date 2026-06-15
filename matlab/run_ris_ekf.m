function x_est = run_ris_ekf(positionMeasurements)
%RUN_RIS_EKF Track 3D RIS positions with the archived six-state settings.
%
% The state and observation models are linear, so this EKF is numerically
% equivalent to a standard Kalman filter for this constant-velocity model.

numMeasurements = size(positionMeasurements,1);
x_est = zeros(6,numMeasurements);
P_est = zeros(6,6,numMeasurements);
x_est(:,1) = [14;27;11;7;3;4];
P_est(:,:,1) = 0.01*eye(6);
Q = diag([0.01,10.01,0.01,0.01,0.01,0.01].^2);
R = diag([0.02,0.00002,0.02].^2);
dt = 0.5;
F = [eye(3),eye(3)*dt;zeros(3),eye(3)];
H = [eye(3),zeros(3)];

for measurementIndex = 1:numMeasurements
    if measurementIndex > 1
        x_pred = F*x_est(:,measurementIndex-1);
        P_pred = F*P_est(:,:,measurementIndex-1)*F'+Q;
    else
        x_pred = x_est(:,1);
        P_pred = P_est(:,:,1);
    end

    measurement = positionMeasurements(measurementIndex,:)';
    residual = measurement-H*x_pred;
    residualCovariance = H*P_pred*H'+R;
    kalmanGain = P_pred*H'/residualCovariance;
    x_est(:,measurementIndex) = x_pred+kalmanGain*residual;
    P_est(:,:,measurementIndex) = ...
        (eye(6)-kalmanGain*H)*P_pred;
end
end
