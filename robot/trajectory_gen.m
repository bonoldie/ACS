close all;
clear;
clc;

seed = 42;
rng(seed, 'twister');

addpath(genpath("."));

%% Load numerical robot model

load("robot_model.mat", "myRobot");

%% Trajectory settings

Ti = 0;
Tf = 20;
steps = 20000;

ts = linspace(Ti, Tf, steps + 1);
Ns = numel(ts);
T = Tf - Ti;

effortLimit = [120; 100; 70];          % [Nm; N; Nm]
targetLimit = 0.95 * effortLimit;

% Nominal configuration [rad; m; rad].
qHome = [0; 0.05; 0];

%% Random spike settings

numSpikes = 7;

% Maximum pulse amplitudes [rad; m; rad].
pulseAmplitude = [0.30; 0.025; 0.40];

% Independent random centres for each joint, away from the endpoints.
edgeMargin = 0.6;
centres = sort( ...
    Ti + edgeMargin ...
    + (T - 2*edgeMargin)*rand(3, numSpikes), 2);

% Random widths between 0.07 and 0.16 seconds.
pulseWidth = 0.07 + (0.16 - 0.07)*rand(3, numSpikes);

% Random signs and magnitudes between 40% and 100%.
pulseWeights = (2*randi([0 1], 3, numSpikes) - 1) ...
    .* (0.4 + 0.6*rand(3, numSpikes));


%% Multisine settings

% Frequencies are harmonics / T [Hz].
harmonics = [
    1  3  7  11  17;
    2  5  8  13  19;
    1  4  9  14  21
];

sineAmplitude = [pi/10; 0.06; pi];  % [rad; m; rad]

K = size(harmonics, 2);

spectralWeights = 1 ./ sqrt(1:K);
spectralWeights = spectralWeights / sum(spectralWeights);

phases = 2*pi*rand(3, K);

%% Generate unscaled profiles and analytical derivatives

qProfile   = zeros(3, Ns);
dqProfile  = zeros(3, Ns);
ddqProfile = zeros(3, Ns);

for j = 1:3

    % Sustained multisine excitation.
    for k = 1:K
        omega = 2*pi*harmonics(j,k) / T;
        phi = phases(j,k);
        A = sineAmplitude(j) * spectralWeights(k);

        angle = omega*(ts - Ti) + phi;

        qProfile(j,:) = qProfile(j,:) ...
            + A*sin(angle);

        dqProfile(j,:) = dqProfile(j,:) ...
            + A*omega*cos(angle);

        ddqProfile(j,:) = ddqProfile(j,:) ...
            - A*omega^2*sin(angle);
    end

    % Random localized smooth spikes.
    for k = 1:numSpikes
        sigma = pulseWidth(j,k);
        u = (ts - centres(j,k)) / sigma;

        pulse = pulseAmplitude(j) * pulseWeights(j,k) ...
            * exp(-0.5*u.^2);

        qProfile(j,:) = qProfile(j,:) + pulse;

        dqProfile(j,:) = dqProfile(j,:) ...
            - (u / sigma) .* pulse;

        ddqProfile(j,:) = ddqProfile(j,:) ...
            + ((u.^2 - 1) / sigma^2) .* pulse;
    end
end

%% Check nominal holding effort

homeState = num2cell([qHome; zeros(6,1)]);
homeEffort = myRobot.func.tau(homeState{:});
homeEffort = homeEffort(:);

if numel(homeEffort) ~= 3 || any(~isfinite(homeEffort))
    error('The model must return three finite joint efforts.');
end

if any(abs(homeEffort) >= targetLimit)
    error(['Holding effort at qHome exceeds the design target. ' ...
           'Choose a different nominal configuration.']);
end

%% Scale the complete trajectory to satisfy sampled effort limits

scale = 1;
shrinkFactor = 0.8;
maxAttempts = 60;

accepted = false;
torques = zeros(3, Ns);

for attempt = 1:maxAttempts

    traj_eval   = qHome + scale*qProfile;
    dtraj_eval  = scale*dqProfile;
    ddtraj_eval = scale*ddqProfile;

    for i = 1:Ns
        state = num2cell([
            traj_eval(:,i);
            dtraj_eval(:,i);
            ddtraj_eval(:,i)
        ]);

        effort = myRobot.func.tau(state{:});
        torques(:,i) = effort(:);
    end

    if any(~isfinite(torques(:)))
        error('The dynamics model returned NaN or Inf.');
    end

    peakEffort = max(abs(torques), [], 2);

    if all(peakEffort <= targetLimit)
        accepted = true;
        break;
    end

    scale = shrinkFactor * scale;
end

if ~accepted
    error('No feasible trajectory found after %d attempts.', maxAttempts);
end

fprintf('Accepted amplitude scale: %.6f\n', scale);
fprintf('Peak effort joint 1: %.3f Nm\n', peakEffort(1));
fprintf('Peak effort joint 2: %.3f N\n', peakEffort(2));
fprintf('Peak effort joint 3: %.3f Nm\n', peakEffort(3));

%% Package generated trajectory
% Each signal is 3 x Ns; time is 1 x Ns.

trajectory.time = ts;
trajectory.q = traj_eval;
trajectory.qd = dtraj_eval;
trajectory.qdd = ddtraj_eval;
trajectory.effort = torques;
trajectory.scale = scale;
trajectory.effortLimit = effortLimit;
trajectory.seed = seed;

%% Plot position, velocity, acceleration and effort

figure('Color', 'w', 'Name', 'Multisine + spike trajectory');
tiledlayout(3, 4, 'TileSpacing', 'compact', 'Padding', 'compact');

positionUnits = {'rad', 'm', 'rad'};
velocityUnits = {'rad/s', 'm/s', 'rad/s'};
accelerationUnits = {'rad/s^2', 'm/s^2', 'rad/s^2'};
effortUnits = {'Nm', 'N', 'Nm'};

for j = 1:3

    nexttile;
    plot(ts, traj_eval(j,:), 'LineWidth', 1.1);
    grid on;
    xlabel('Time [s]');
    ylabel(sprintf('q_%d [%s]', j, positionUnits{j}));
    title(sprintf('Joint %d position', j));

    nexttile;
    plot(ts, dtraj_eval(j,:), 'LineWidth', 1.1);
    grid on;
    xlabel('Time [s]');
    ylabel(sprintf('Velocity [%s]', velocityUnits{j}));
    title(sprintf('Joint %d velocity', j));

    nexttile;
    plot(ts, ddtraj_eval(j,:), 'LineWidth', 1.1);
    grid on;
    xlabel('Time [s]');
    ylabel(sprintf('Acceleration [%s]', accelerationUnits{j}));
    title(sprintf('Joint %d acceleration', j));

    nexttile;
    plot(ts, torques(j,:), 'LineWidth', 1.1);
    hold on;
    yline(effortLimit(j), 'r--');
    yline(-effortLimit(j), 'r--');
    grid on;
    ylim(1.1 * [-effortLimit(j), effortLimit(j)]);
    xlabel('Time [s]');
    ylabel(sprintf('Effort [%s]', effortUnits{j}));
    title(sprintf('Joint %d: peak %.2f %s', ...
        j, peakEffort(j), effortUnits{j}));
end