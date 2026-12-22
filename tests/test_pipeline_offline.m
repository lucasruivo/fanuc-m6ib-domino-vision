%% test_pipeline_offline.m
% Offline self-test (no robot, no camera). Renders a synthetic scene with the REAL
% calibration (bank pieces at different support heights, board on the table) and checks
% geometry, height-level recognition, vision, planning, verification and the "missing
% conditions" statuses. Run from MATLAB:  run('tests/test_pipeline_offline.m')

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(repoDir, 'src')));
addpath(fullfile(repoDir, 'tests', 'helpers'));

[cameraParams, tform, tableData] = load_calibrations(repoDir);
cfg = create_config(tableData);
cfg.simulationMode = true;
cfg.bank.levelsMM = [0 60];                      % table + one 60 mm black support
cfg.bank.calibrated = true;
cfg.bank.sizeBias = 0;                           % tests must not depend on the saved bias
cfg.zSafe = cfg.zDominoTop + 60 + cfg.safeClearanceMM;
planes = build_planes(tform, cameraParams, cfg);
imgSize = cameraParams.ImageSize;                % [H W]
planeAt = @(L) planes.bank([planes.bank.levelMM] == L).plane;

nFail = 0;
check = @(cond, msg) report(cond, msg);

%% 1. Geometry: table plane equals the original homography, planes round-trip
pts = [640 480; 300 300; 900 600];
ref = transformPointsForward(tform, pts);
nFail = nFail + check(max(abs(px2mm(planes.table, pts) - ref), [], 'all') < 1e-6, ...
                      'table plane reproduces the calibrated homography');
nFail = nFail + check(max(abs(mm2px(planeAt(60), px2mm(planeAt(60), pts)) - pts), [], 'all') < 1e-6, ...
                      'pixel <-> mm round trip on a raised plane');

%% 2. Synthetic scene: spec = [X Y angle valueA valueB level]
bankDef = [ 20 5 5 60 300 330;
           -35 2 4 0 420 520;
           70 3 5 0 280 700 ];      % [angle valueA valueB level pixelU pixelV]
bank = zeros(size(bankDef, 1), 6);
for k = 1:size(bankDef, 1)      % positions from pixels inside the left image half (any calibration)
    xy = px2mm(planeAt(bankDef(k, 4)), bankDef(k, 5:6));
    bank(k, :) = [xy bankDef(k, 1:4)];
end
board = [cfg.initialBoardPosMM 90 5 5];          % first piece already on the board

black = zeros(imgSize(1), imgSize(2), 3, 'uint8') + 12;
imgBank = black;
for k = 1:size(bank, 1)
    imgBank = paint_domino(imgBank, planeAt(bank(k, 6)), bank(k, 1:5));
end
imgBoard = paint_domino(imgBank, planes.tableTop, board);

%% 3. Empty board: detection, levels, planning
ctx = make_ctx(cfg, planes, cameraParams, imgBank);
scene = perceive_scene(ctx);

nFail = nFail + check(height(scene.availablePieces) == 3, 'bank: 3 pieces detected');
if height(scene.availablePieces) == 3
    errs = zeros(3, 1);
    for k = 1:3
        d = scene.leftDominoes(k);
        [~, idx] = min(vecnorm(bank(:, 1:2) - d.center_mm, 2, 2));
        errs(k) = norm(bank(idx, 1:2) - d.center_mm);
        nFail = nFail + check(isequal(sort([d.num1 d.num2]), sort(bank(idx, 4:5))), ...
                              sprintf('bank piece %d: pips read correctly', k));
        nFail = nFail + check(d.levelMM == bank(idx, 6) && ~d.ambiguous, ...
                              sprintf('bank piece %d: height level %.0f mm recognised (gap %.3f)', k, bank(idx, 6), d.levelGap));
    end
    nFail = nFail + check(max(errs) < 2.5, sprintf('bank positions within 2.5 mm (max %.2f mm)', max(errs)));
end
nFail = nFail + check(isempty(scene.openEnds), 'board detected as empty');

[plan, status] = plan_robot_move(scene, ctx);
nFail = nFail + check(strcmp(status, 'ok'), 'empty board: move planned');
if strcmp(status, 'ok')
    nFail = nFail + check(isequal(sort([plan.piece.ValueA plan.piece.ValueB]), [5 5]), 'start piece [5|5] chosen');
    nFail = nFail + check(abs(plan.Z_pick - (cfg.zPick + 60)) < 1e-9, 'pick height = zPick + 60 mm support');
    nFail = nFail + check(norm([plan.X_place plan.Y_place] - cfg.initialBoardPosMM) < 1e-6, ...
                          'first piece goes to the start pose');
    nFail = nFail + check(plan.Z_pick - cfg.zPlace >= 50, ...
                          sprintf('pick and place planes differ by %.1f mm (requirement A)', plan.Z_pick - cfg.zPlace));
end

%% 4. Apparent-size bias: a blurred image is recognised once the bias is calibrated
blurred = imgBank;
for c = 1:3
    blurred(:, :, c) = imdilate(blurred(:, :, c), strel('disk', 1));    % domino blobs grow ~1 px per side
end
ctxB = make_ctx(cfg, planes, cameraParams, blurred);
sceneB0 = perceive_scene(ctxB);                                          % no bias correction
wrong0 = nnz(arrayfun(@(d) d.levelMM ~= nearest_level(bank, d.center_mm), sceneB0.leftDominoes));

% bias from the level-0 pieces, exactly as calibrate_bank_levels.m does it
cfgM = cfg; cfgM.dominoTolMM = 30; cfgM.bank.sizeBias = 0;
dTable = detect_dominoes(blurred(:, 1:floor(imgSize(2)/2), :), 0, struct('levelMM', 0, 'plane', planeAt(0)), cfgM);
dTable = dTable(arrayfun(@(d) nearest_level(bank, d.center_mm) == 0, dTable));
ratios = arrayfun(@(x) (x.length_mm * x.width_mm) / (cfg.dominoLengthMM * cfg.dominoWidthMM), dTable);
cfgBias = cfg; cfgBias.bank.sizeBias = sqrt(mean(ratios)) - 1;
ctxB.cfg = cfgBias;
sceneB1 = perceive_scene(ctxB);
wrong1 = nnz(arrayfun(@(d) d.levelMM ~= nearest_level(bank, d.center_mm), sceneB1.leftDominoes));
fprintf('  (blurred image: bias %.1f %%, wrong levels without correction: %d, with correction: %d)\n', ...
        100 * cfgBias.bank.sizeBias, wrong0, wrong1);
nFail = nFail + check(numel(sceneB1.leftDominoes) == 3 && wrong1 == 0, ...
                      'levels recognised after calibrating the size bias');

%% 5. Board with the first piece: docking on the table
ctx2 = make_ctx(cfg, planes, cameraParams, imgBoard);
scene2 = perceive_scene(ctx2);
nFail = nFail + check(isequal(scene2.openEnds, [5 5]), 'board: open ends [5 5]');
[plan2, status2] = plan_robot_move(scene2, ctx2);
nFail = nFail + check(strcmp(status2, 'ok'), sprintf('docking planned (%s)', status2));
if strcmp(status2, 'ok')
    nFail = nFail + check(abs(plan2.X_place - cfg.initialBoardPosMM(1)) < 8, 'docked piece stays on the board axis');
    dy = plan2.Y_place - cfg.initialBoardPosMM(2);
    nFail = nFail + check(abs(dy) > 25, 'docked piece lies beside the first one');

    % verification: synthesise the board after the move and compare
    after = paint_domino(imgBoard, planes.tableTop, [plan2.X_place plan2.Y_place plan2.anglePlace ...
                                                     plan2.piece.ValueA plan2.piece.ValueB]);
    scene3 = perceive_scene(make_ctx(cfg, planes, cameraParams, after));
    v = verify_move(scene3, plan2, cfg);
    nFail = nFail + check(v.placeOK, sprintf('verification: placement confirmed (%.1f mm, %.1f deg)', v.placeErrMM, v.placeErrDeg));
    v2 = verify_move(scene2, plan2, cfg);
    nFail = nFail + check(~v2.placeOK, 'verification: missing piece is reported as a placement failure');
end

%% 6. Missing conditions
ctx5 = make_ctx(cfg, planes, cameraParams, black);
[~, st5] = plan_robot_move(perceive_scene(ctx5), ctx5);
nFail = nFail + check(strcmp(st5, 'no-bank'), 'no pieces -> status no-bank');

noMatchImg = paint_domino(black, planeAt(0), [780 -120 20 2 4]);
noMatchImg = paint_domino(noMatchImg, planes.tableTop, board);
ctx6 = make_ctx(cfg, planes, cameraParams, noMatchImg);
[~, st6] = plan_robot_move(perceive_scene(ctx6), ctx6);
nFail = nFail + check(strcmp(st6, 'no-match'), 'no compatible piece -> status no-match');

%% Summary
if nFail == 0
    fprintf('\nALL CHECKS PASSED\n');
else
    error('test_pipeline_offline:Failed', '%d check(s) failed.', nFail);
end

%% ----------------------------------------------------------------------
function ctx = make_ctx(cfg, planes, cameraParams, img)
    ctx = struct('cfg', cfg, 'planes', planes, 'cameraParams', cameraParams, ...
                 'cam', camera_open([], 'Image', img, 'Undistorted', true), ...
                 'robCOMM', [], 'retract', [], 'state', GameState());
end

function L = nearest_level(bank, centerMM)
    [~, idx] = min(vecnorm(bank(:, 1:2) - centerMM, 2, 2));
    L = bank(idx, 6);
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
