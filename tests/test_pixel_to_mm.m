%% test_pixel_to_mm.m
% Quick sanity test with the real camera: detects the first domino of the bank and prints
% its robot (X, Y) with and without the height correction (the domino top is 30 mm plus the
% support level above the calibration plane). Use it to compare against a position touched with the gripper.

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(repoDir, 'src')));

[cameraParams, tform, tableData] = load_calibrations(repoDir);
cfg = create_config(tableData);
planes = build_planes(tform, cameraParams, cfg);

cam = camera_open(cameraParams.ImageSize);
img = camera_snapshot(cam, cameraParams);
camera_close(cam);

dominoes = detect_dominoes(img(:, 1:floor(size(img, 2) / 2), :), 0, planes.bank, cfg);
if isempty(dominoes)
    error('No domino detected in the left half of the image!');
end

d = dominoes(1);
tableXY = px2mm(planes.table, d.center_px);
fprintf('Domino [%d|%d] centre pixel (%.1f, %.1f), support level +%.0f mm\n', d.num1, d.num2, d.center_px(1), d.center_px(2), d.levelMM);
fprintf('  Top-face plane (used by the game): X = %.2f, Y = %.2f mm\n', d.center_mm(1), d.center_mm(2));
fprintf('  Table plane (no height correction): X = %.2f, Y = %.2f mm\n', tableXY(1), tableXY(2));
fprintf('  Difference: %.2f mm | angle %.1f deg\n', norm(d.center_mm - tableXY), d.angle_mm);

figure('Name', 'Pixel-to-mm Test');
imshow(img); hold on;
plot(d.center_px(1), d.center_px(2), 'g+', 'MarkerSize', 15, 'LineWidth', 2);
title(sprintf('Target -> X: %.1f mm | Y: %.1f mm | Angle: %.1f deg', ...
              d.center_mm(1), d.center_mm(2), d.angle_mm));
