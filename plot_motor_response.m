% Run this script from MATLAB to plot the measured encoder capture and fit G(s).
projectFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(projectFolder, 'Tools', 'motor_lab'));
% Use the newest successful CSV, including captures with changed PWM pulses.
captures = dir(fullfile(projectFolder, 'motor_captures', '*', 'response.csv'));
assert(~isempty(captures), 'No response.csv found. Run motor capture first.');
[~, newest] = max([captures.datenum]);
csvPath = fullfile(captures(newest).folder, captures(newest).name);
fprintf('Plotting %s\n', csvPath);
models = identify_motor_csv(csvPath);
G_left = models{1};
G_right = models{2};
