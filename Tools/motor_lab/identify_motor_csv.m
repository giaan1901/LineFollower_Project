function models = identify_motor_csv(csvPath)
% Fit each encoder response using System Identification Toolbox.
% Usage: models = identify_motor_csv('path/to/response.csv');
% Input: PWM fraction. Output: signed counts/s (no encoder CPR required).
% Encoder speed is an interval average; time constants near Ts are uncertain.
if nargin < 1
    [name, folder] = uigetfile('*.csv', 'Select Motor Lab response.csv');
    if isequal(name, 0), models = {}; return; end
    csvPath = fullfile(folder, name);
end
T = readtable(csvPath);
required = {'time_ms','dt_ms','left_pwm','right_pwm', ...
    'left_counts_s','right_counts_s'};
assert(all(ismember(required, T.Properties.VariableNames)), ...
    'Select a response.csv exported by Motor Lab.');
assert(height(T) > 20, 'Capture is too short.');
dt = T.dt_ms / 1000;
t = T.time_ms / 1000;
assert(all(isfinite(dt) & dt > 0) && all(isfinite(t)), ...
    'Invalid sample timing.');
Ts = median(dt);
assert(all(abs(dt - Ts) < 1e-9) && ...
    all(abs(diff(t) - Ts) < 1e-9), ...
    'Nonuniform timing: repeat capture without halting the MCU.');
names = {'left','right'};
models = cell(1, 2);
outputFolder = fileparts(csvPath);
if isempty(outputFolder), outputFolder = pwd; end
report = fullfile(outputFolder, 'matlab_transfer_functions.txt');
diary(report);
cleanup = onCleanup(@() diary('off'));
rawFigure = figure('Name', 'Measured motor response', 'Color', 'w');
subplot(3,1,1);
stairs([t(1)-dt(1); t], [T.left_pwm; T.left_pwm(end)]);
hold on;
stairs([t(1)-dt(1); t], [T.right_pwm; T.right_pwm(end)], '--');
ylabel('PWM fraction'); legend('Left', 'Right'); grid on;
title('Measured encoder response (10 ms interval averages)');
subplot(3,1,2);
plot(t, T.left_counts_s); ylabel('Left (counts/s)'); grid on;
subplot(3,1,3);
plot(t, T.right_counts_s); ylabel('Right (counts/s)');
xlabel('Time (s)'); grid on;
saveas(rawFigure, fullfile(outputFolder, 'matlab_measured_response.png'));
for motor = 1:2
    u = T.([names{motor} '_pwm']);
    y = T.([names{motor} '_counts_s']);
    assert(all(isfinite(u)) && all(isfinite(y)), 'Invalid signal values.');
    active = find(u ~= 0);
    assert(numel(active) >= 20 && active(1) > 5, ...
        'Need a stopped baseline followed by powered encoder samples.');
    assert(all(u(active(1):active(end)) ~= 0), ...
        'Expected one uninterrupted powered run.');
    % Exclude stopping: braking can have different dynamics.
    baseline = mean(y(1:active(1)-1));
    used = 1:active(end);
    assert(max(abs(y(used) - baseline)) > 0, ...
        'No encoder response: check encoder wiring and motor power.');
    data = iddata(y(used) - baseline, u(used), Ts);
    data.InputName = 'PWM fraction';
    data.OutputName = [names{motor} ' encoder speed'];
    data.OutputUnit = 'counts/s';
    data.TimeUnit = 'seconds';
    data.InterSample = 'zoh';
    % One continuous-time pole, no zeros or fitted transport delay.
    models{motor} = tfest(data, 1, 0);
    fprintf('\n%s motor: PWM fraction -> counts/s\n', names{motor});
    disp(models{motor});
    [num, den] = tfdata(models{motor}, 'v');
    K = num(end) / den(end);
    tau = den(end-1) / den(end);
    fprintf('G(s) = %.8g / (%.8g*s + 1)\n', K, tau);
    fprintf('DC gain: %.8g counts/s per PWM fraction; tau: %.8g s\n', K, tau);
    if tau < 5*Ts
        warning('Time constant is near sampling resolution; validate with faster capture.');
    end
    fitFigure = figure('Name', [names{motor} ' motor identification']);
    compare(data, models{motor});
    grid on;
    saveas(fitFigure, fullfile(outputFolder, ['matlab_' names{motor} '_fit.png']));
    savefig(fitFigure, fullfile(outputFolder, ['matlab_' names{motor} '_fit.fig']));
end
save(fullfile(outputFolder, 'matlab_models.mat'), 'models', 'Ts');
fprintf('\nSaved plots, models and transfer functions to %s\n', outputFolder);
end
