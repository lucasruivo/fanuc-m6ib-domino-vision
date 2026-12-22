%% detect_table_corners.m
% Step 2: captures an undistorted image of the flat checkerboard on the table, detects
% every inner corner and the 4 extreme ones (P1..P4), and saves them for step 3.
%
% Corner indexing (used in compute_table_homography.m): [row col], row 1..nRows,
% col 1..nCols; P1 = [1 1], P2 = [nRows 1], P3 = [1 nCols], P4 = [nRows nCols].

clear; clc; close all;

calibDir = fileparts(mfilename('fullpath'));
repoDir  = fileparts(calibDir);
addpath(genpath(fullfile(repoDir, 'src')));

load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');

% 1. Capture frame and remove lens distortion
cam = camera_open(cameraParams.ImageSize);
imgUndistorted = camera_snapshot(cam, cameraParams);
camera_close(cam);

% 2. Detect all inner checkerboard corners
[imagePoints, boardSize] = detectCheckerboardPoints(imgUndistorted);
if isempty(imagePoints)
    error('Checkerboard not detected! Check lighting and ensure all squares are visible.');
end

nRows = boardSize(1) - 1;
nCols = boardSize(2) - 1;
numPts = size(imagePoints, 1);
cornerIdx = [1, nRows, numPts - nRows + 1, numPts];
ptsImage = imagePoints(cornerIdx, :);

% 3. Display every corner as [row,col] and the 4 extreme ones as P1..P4
figure('Name', 'Table Calibration Points');
imshow(imgUndistorted); hold on;
plot(imagePoints(:, 1), imagePoints(:, 2), 'g.', 'MarkerSize', 10);
for k = 1:numPts
    r = mod(k - 1, nRows) + 1;
    c = floor((k - 1) / nRows) + 1;
    text(imagePoints(k, 1) + 3, imagePoints(k, 2) - 3, sprintf('%d,%d', r, c), ...
         'Color', 'c', 'FontSize', 7);
end
for k = 1:4
    plot(ptsImage(k, 1), ptsImage(k, 2), 'ro', 'MarkerSize', 14, 'LineWidth', 2);
    text(ptsImage(k, 1) + 10, ptsImage(k, 2), sprintf('P%d', k), ...
         'Color', 'yellow', 'FontSize', 14, 'FontWeight', 'bold', 'BackgroundColor', 'black');
end
title('DO NOT MOVE THE BOARD! Touch P1..P4 (and extra [row,col] corners to validate) with the closed gripper.');

save(fullfile(calibDir, 'temp_checkerboard_corners.mat'), 'ptsImage', 'imagePoints', 'boardSize');
fprintf('Saved %d corners (%d x %d inner grid) to calibration/temp_checkerboard_corners.mat.\n', ...
        numPts, nRows, nCols);
