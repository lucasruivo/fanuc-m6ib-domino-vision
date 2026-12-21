%% test_vision.m
% Standalone vision test with the real camera: runs the SAME detection code as the game
% (src/vision) on a live frame and prints the dominoes of both halves.

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(repoDir, 'src')));

[cameraParams, tform, tableData] = load_calibrations(repoDir);
cfg = create_config(tableData);
cfg.showVisionDebug = true;
planes = build_planes(tform, cameraParams, cfg);

cam = camera_open(cameraParams.ImageSize);
camCleanup = onCleanup(@() camera_close(cam));

ctx = struct('cfg', cfg, 'planes', planes, 'cameraParams', cameraParams, ...
             'cam', cam, 'robCOMM', [], 'retract', [], 'state', GameState());
scene = perceive_scene(ctx);
print_scene(scene);

fprintf('\n%-4s %-8s %-22s %-10s %s\n', 'ID', 'Pips', 'Centre (mm)', 'Angle (deg)', 'Level');
for i = 1:numel(scene.leftDominoes)
    d = scene.leftDominoes(i);
    fprintf('%-4d [%d|%d]    (%7.1f, %7.1f)      %7.1f   (bank, +%.0f mm)\n', ...
            d.id, d.num1, d.num2, d.center_mm(1), d.center_mm(2), d.angle_mm, d.levelMM);
end
for i = 1:numel(scene.rightDominoes)
    d = scene.rightDominoes(i);
    fprintf('%-4d [%d|%d]    (%7.1f, %7.1f)      %7.1f   (board)\n', ...
            d.id, d.num1, d.num2, d.center_mm(1), d.center_mm(2), d.angle_mm);
end

update_visualization([], scene, [], 'test', cfg);
