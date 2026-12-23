% Computes pixel-to-table homography and saves calibrated Z heights and orientation.

clear; clc;

calibDir = fileparts(mfilename('fullpath'));
if isempty(calibDir), calibDir = pwd; end
load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');
load(fullfile(calibDir, 'temp_checkerboard_corners.mat'), 'ptsImage');

% Robot [X, Y] (mm) at corners P1..P4
ptsRobot = [
    703.817,  -43.472;   % P1
    703.819, -185.001;   % P2
    849.735,  -40.780;   % P3
    852.039, -183.612    % P4
];

% Reference Z heights (mm) and vertical gripper orientation (deg)
Z_domino_top = 109.444;
W_vertical   = 179.222;
P_vertical   =  -0.396;
R_base       = -88.973;

Z_safe = Z_domino_top + 60;
Z_pick = Z_domino_top - 15;

% Projective transform (pixels -> mm)
tform = fitgeotform2d(ptsImage, ptsRobot, 'projective');

% Reprojection error
ptsCheck = transformPointsForward(tform, ptsImage);
errorsMM = sqrt(sum((ptsCheck - ptsRobot).^2, 2));
fprintf('Mean plane-to-plane calibration error: %.2f mm\n', mean(errorsMM));

save(fullfile(calibDir, 'table_homography.mat'), 'tform', 'cameraParams', ...
     'Z_domino_top', 'Z_safe', 'Z_pick', ...
     'W_vertical', 'P_vertical', 'R_base');
disp('File "calibration/table_homography.mat" saved successfully!');
