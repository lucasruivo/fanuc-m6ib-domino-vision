%% test_turn_flow_mock.m
% Offline test of the whole robot turn (plan -> Pick & Place -> verify -> retry / error
% recovery) with a FAKE Fanuc (tests/mocks) and synthetic camera frames. No hardware needed.
% The start piece sits on a 60 mm black support and must be placed on the table.
% Run from MATLAB:  run('tests/test_turn_flow_mock.m')

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(repoDir, 'src')));
addpath(fullfile(repoDir, 'fanuctoolbox'));
addpath(fullfile(repoDir, 'tests', 'helpers'));
addpath(fullfile(repoDir, 'tests', 'mocks'));          % shadows the real toolbox calls
pathCleanup = onCleanup(@() rmpath(fullfile(repoDir, 'tests', 'mocks')));

[cameraParams, tform, tableData] = load_calibrations(repoDir);
cfg = create_config(tableData);
cfg.bank.levelsMM = [0 60];
cfg.bank.calibrated = true;
cfg.bank.sizeBias = 0;                           % tests must not depend on the saved bias
cfg.zSafe = cfg.zDominoTop + 60 + cfg.safeClearanceMM;
cfg.simulationMode = false;
planes = build_planes(tform, cameraParams, cfg);
imgSize = cameraParams.ImageSize;
planeAt = @(L) planes.bank([planes.bank.levelMM] == L).plane;

nFail = 0;
check = @(cond, msg) report(cond, msg);

% spec = [X Y angle valueA valueB level]
bankDef = [ 20 5 5 60 300 330;
           -35 2 4 0 420 520;
           70 1 3 0 280 700 ];      % [angle valueA valueB level pixelU pixelV]
bank = zeros(size(bankDef, 1), 6);
for k = 1:size(bankDef, 1)      % positions from pixels inside the left image half (any calibration)
    xy = px2mm(planeAt(bankDef(k, 4)), bankDef(k, 5:6));
    bank(k, :) = [xy bankDef(k, 1:4)];
end

black = zeros(imgSize(1), imgSize(2), 3, 'uint8') + 12;
frameBefore = black;
for k = 1:size(bank, 1)
    frameBefore = paint_domino(frameBefore, planeAt(bank(k, 6)), bank(k, 1:5));
end
frameAfter = black;                                  % [5|5] left the bank and sits on the table
for k = 2:size(bank, 1)
    frameAfter = paint_domino(frameAfter, planeAt(bank(k, 6)), bank(k, 1:5));
end
frameAfter = paint_domino(frameAfter, planes.tableTop, [cfg.initialBoardPosMM 90 5 5]);

retract = struct('useJoints', false, 'joints', zeros(1, 6), 'j6Neutral', cfg.rBase, ...
                 'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, cfg.rBase]);

%% 1. Successful turn: piece taken from the support and placed on the table
mock_state('reset');
ctx = make_ctx(cfg, planes, cameraParams, {frameBefore, frameAfter}, retract);
scene = perceive_scene(ctx);
[~, outcome] = take_robot_turn(scene, ctx);
log = mock_state('getlog');
nFail = nFail + check(strcmp(outcome, 'done'), 'successful turn -> outcome "done"');
nFail = nFail + check(sum(startsWith(log, 'CLOSE')) == 1 && sum(startsWith(log, 'OPEN')) == 2, ...
                      'gripper: 1 close (pick) and 2 opens (before pick, release)');
nFail = nFail + check(any(startsWith(log, 'MOVE') & contains(log, sprintf(' %.1f', cfg.zPick + 60))), ...
                      sprintf('robot descended to the support level Z=%.1f to pick', cfg.zPick + 60));
nFail = nFail + check(any(startsWith(log, 'MOVE') & endsWith(log, sprintf(' %.1f', cfg.zPlace))), ...
                      sprintf('robot descended to the table Z=%.1f to place', cfg.zPlace));

%% 2. Grasp failure: the piece stays on the bank -> retried, then reported
mock_state('reset');
ctx = make_ctx(cfg, planes, cameraParams, {frameBefore, frameBefore, frameBefore, frameBefore}, retract);
scene = perceive_scene(ctx);
[~, outcome] = take_robot_turn(scene, ctx);
log = mock_state('getlog');
nFail = nFail + check(strcmp(outcome, 'pick-failed'), 'failed grasp -> outcome "pick-failed"');
nFail = nFail + check(sum(startsWith(log, 'CLOSE')) == cfg.maxAttempts, ...
                      sprintf('failed grasp retried (%d pick attempts)', cfg.maxAttempts));

%% 3. Robot error mid-motion: safe retract and clean outcome
mock_state('reset');
mock_state('failafter', 4);                          % the 4th Cartesian move fails
ctx = make_ctx(cfg, planes, cameraParams, {frameBefore, frameBefore}, retract);
scene = perceive_scene(ctx);
[~, outcome] = take_robot_turn(scene, ctx);
log = mock_state('getlog');
nFail = nFail + check(strcmp(outcome, 'robot-error'), 'motion error -> outcome "robot-error"');
lastMove = log{find(startsWith(log, 'MOVE'), 1, 'last')};
nFail = nFail + check(contains(lastMove, sprintf('%.1f', cfg.retractCartXYZ(3))), ...
                      'after the error the robot retracted to the safe pose');

%% 4. Nothing on the bank: the turn is passed without moving the robot
mock_state('reset');
ctx = make_ctx(cfg, planes, cameraParams, {black}, retract);
scene = perceive_scene(ctx);
[~, outcome] = take_robot_turn(scene, ctx);
nFail = nFail + check(strcmp(outcome, 'no-bank') && isempty(mock_state('getlog')), ...
                      'empty bank -> turn passed, robot did not move');

if nFail == 0
    fprintf('\nALL CHECKS PASSED\n');
else
    error('test_turn_flow_mock:Failed', '%d check(s) failed.', nFail);
end

%% ----------------------------------------------------------------------
function ctx = make_ctx(cfg, planes, cameraParams, frames, retract)
    counter = GameState();      % handle object used as a frame counter
    cam = camera_open([], 'Source', @() next_frame(frames, counter), 'Undistorted', true);
    ctx = struct('cfg', cfg, 'planes', planes, 'cameraParams', cameraParams, 'cam', cam, ...
                 'robCOMM', struct('handle', []), 'retract', retract, 'state', GameState());
end

function img = next_frame(frames, counter)
    counter.turn = min(counter.turn + 1, numel(frames));
    img = frames{counter.turn};
end

function n = report(cond, msg)
    if cond
        fprintf('  [ OK ] %s\n', msg);
        n = 0;
    else
        fprintf('  [FAIL] %s\n', msg);
        n = 1;
    end
end
