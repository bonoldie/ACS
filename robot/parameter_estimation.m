close all;
clear;
clc;
addpath(genpath("."));

%% Load the model and the data saved by trajectory_gen.m
load("robot_model.mat", "myRobot");
trajectoryFile = "sys_id_trajectory.mat";
load(trajectoryFile, "trajectory");

ts = trajectory.time(:)';
n = myRobot.DOF;
validationSeconds = 2;
assert(validationSeconds > 0 && validationSeconds < ts(end) - ts(1), ...
    'Validation duration must be positive and shorter than the trajectory.');
train = ts < ts(end) - validationSeconds;
validation = ~train;

%% Build the regressor using the existing robot geometry
% Each column contains a link's mass and link-frame inertia components:
% [m; Ixx; Iyy; Izz; Iyz; Ixz; Ixy].
params = sym('p', [7 n], 'real');
mySymbolicRobot = myRobot;
mySymbolicRobot.mass = sym(myRobot.mass);
jointLinks = find(ismember(myRobot.jointsType, {'Revolute', 'Prismatic'}));
for j = 1:n
    i = jointLinks(j);
    p = params(:,j);
    mySymbolicRobot.mass(i) = p(1);
    mySymbolicRobot.MoI{i} = [p(2) p(7) p(6); p(7) p(3) p(5); p(6) p(5) p(4)];
end
params = params(:);
mySymbolicRobot.dynamics.B = computeBMatrix(mySymbolicRobot);
mySymbolicRobot.dynamics.C = computeCMatrix(mySymbolicRobot);
mySymbolicRobot.dynamics.G = computeGMatrix(mySymbolicRobot);
state = myRobot.jointsSymbol;
tau = mySymbolicRobot.dynamics.B*state(:,3) + mySymbolicRobot.dynamics.C*state(:,2) + mySymbolicRobot.dynamics.G;
Yfunc = matlabFunction(jacobian(tau, params), 'Vars', {state(:)});

Y_eval = zeros(n*numel(ts), numel(params));
for k = 1:numel(ts)
    rows = (k-1)*n + (1:n);
    Y_eval(rows,:) = Yfunc([trajectory.q(:,k); trajectory.qd(:,k); trajectory.qdd(:,k)]);
end

%% Fit on the initial samples; recreate efforts only on the held-out tail
Y_train = Y_eval(repelem(train, n),:);
estimatedParams = pinv(Y_train) * reshape(trajectory.effort(:,train), [], 1);
Y_validation = Y_eval(repelem(validation, n),:);
recreatedEffort = reshape(Y_validation*estimatedParams, n, []);
validationEffort = trajectory.effort(:,validation);
effortError = validationEffort - recreatedEffort;
validationRMSE = sqrt(mean(effortError.^2, 2));

fprintf('Fit: %.3f-%.3f s; validation: %.3f-%.3f s\n', ts(find(train, 1)), ts(find(train, 1, 'last')), ts(find(validation, 1)), ts(end));
fprintf('Regressor rank: %d / %d (minimum-norm parameter estimate)\n', rank(Y_train), numel(params));
disp(table((1:n)', validationRMSE, 'VariableNames', {'Joint', 'EffortRMSE'}));

%% Validation effort reconstruction and error
figure('Color', 'w', 'Name', 'Parameter estimation validation');
tiledlayout(n, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
effortUnits = {'Nm', 'N', 'Nm'};
for j = 1:n
    nexttile;
    plot(ts(validation), validationEffort(j,:), 'LineWidth', 1.2);
    hold on;
    plot(ts(validation), recreatedEffort(j,:), '--', 'LineWidth', 1.2);
    xlabel('Time [s]');
    ylabel(sprintf('Effort [%s]', effortUnits{j}));
    title(sprintf('Joint %d validation', j));
    legend('Generated effort', 'Recreated effort');
    grid on;

    nexttile;
    plot(ts(validation), effortError(j,:), 'LineWidth', 1.2);
    xlabel('Time [s]');
    ylabel(sprintf('Effort error [%s]', effortUnits{j}));
    title(sprintf('RMSE: %.3g %s', validationRMSE(j), effortUnits{j}));
    grid on;
end
