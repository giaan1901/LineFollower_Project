% Run this script from MATLAB to plot the measured encoder capture and fit G(s).
projectFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(projectFolder, 'Tools', 'motor_lab'));
csvPath = fullfile(projectFolder, 'motor_captures', ...
    '20261114_140647_868162', 'response.csv');
models = identify_motor_csv(csvPath);
G_left = models{1};
G_right = models{2};
