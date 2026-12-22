%% pick_workspace_points.m
% Optional step 2b: collects extra calibration points spread over the WHOLE working area,
% so the pixel -> robot map is interpolated (not extrapolated) where the game operates.
%
% Procedure:
%   1. Stick small tape crosses on the TABLE surface (not on top of the black blocks) covering
%      both halves of the image: the bank side and the assembly-board side. Do not move
%      them afterwards.
%   2. Run this script, enter the number of crosses and click each one in the image.
%   3. Touch every cross with the closed gripper tip and write the robot [X Y] (mm), in the
%      same order, into extraPointsRobot in compute_table_homography.m.

clear; clc; close all;

calibDir = fileparts(mfilename('fullpath'));
repoDir  = fileparts(calibDir);
addpath(genpath(fullfile(repoDir, 'src')));

load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');

cam = camera_open(cameraParams.ImageSize);
img = camera_snapshot(cam, cameraParams);
camera_close(cam);

n = input('How many crosses will you click? ');
figure('Name', 'Workspace calibration points');
imshow(img);
title(sprintf('Click %d crosses in the order you will touch them with the robot', n));
[x, y] = ginput(n);
ptsPx = [x, y];

hold on;
plot(ptsPx(:, 1), ptsPx(:, 2), 'r+', 'MarkerSize', 14, 'LineWidth', 2);
for k = 1:n
    text(ptsPx(k, 1) + 8, ptsPx(k, 2), sprintf('E%d', k), 'Color', 'y', 'FontWeight', 'bold');
end

save(fullfile(calibDir, 'temp_workspace_points.mat'), 'ptsPx');
fprintf('Saved %d pixel points to calibration/temp_workspace_points.mat.\n', n);
fprintf('Now touch E1..E%d with the gripper and fill extraPointsRobot (same order).\n', n);
