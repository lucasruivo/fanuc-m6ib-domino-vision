%% calibrate_bank_levels.m
% Step 4: calibrates the support levels of the piece bank (requirement A: pieces at different
% heights z_i) and the apparent-size bias used by the vision system to tell the levels apart.
%
% How the game finds the height of a piece: a domino closer to the camera looks bigger. For
% each piece the vision system tests every level listed here and keeps the one for which the
% piece measures 60 x 30 mm. This script
%   1. stores the real height of every black support (taken from the robot, not guessed);
%   2. measures how much the camera over-estimates the apparent size (blur, visible domino
%      sides) so the size test is unbiased;
%   3. checks, on the photos you take, that every level is recognised correctly.
%
% Procedure:
%   - Build the black supports (matte black blocks, taller than the domino footprint, so the
%     pieces rest fully on them). Level separation must be >= 50 mm and larger separation
%     makes the recognition more reliable.
%   - For each support (and for the bare table, level 0) lay one domino on it, jog the closed
%     gripper to its top face (vertical gripper, T1/WORLD) and write the robot Z in
%     supportTouchZ below (table first). Level = Z - Z_domino_top.
%   - Run the script; at each prompt lay 1-3 dominoes on that support, spread over the LEFT
%     half of the image, and press ENTER.

clear; clc; close all;

calibDir = fileparts(mfilename('fullpath'));
repoDir  = fileparts(calibDir);
addpath(genpath(fullfile(repoDir, 'src')));

%% USER INPUT: robot Z (mm) touching the TOP of a domino resting on each support
%  First entry = the bare table, i.e. Z_domino_top. One entry per support height.
supportTouchZ = [107.771, 208.723];

[cameraParams, tform, tableData] = load_calibrations(repoDir);
cfg = create_config(tableData);
if any(isnan(supportTouchZ))
    error('Fill supportTouchZ with the robot Z measured on top of a domino on each support (table first).');
end
levelsMM = supportTouchZ - cfg.zDominoTop;
levelsMM = round(levelsMM * 10) / 10;
if levelsMM(1) ~= 0
    fprintf('[WARNING] The first entry should be the table (level 0); it gives %.1f mm.\n', levelsMM(1));
end
fprintf('Support levels above the table: %s mm\n', mat2str(levelsMM));
if max(levelsMM) < 50
    fprintf('[WARNING] The highest support is below 50 mm: requirement A (distinct planes) would not be met.\n');
end
if numel(levelsMM) > 1 && min(diff(sort(levelsMM))) < 40
    fprintf('[WARNING] Two supports are less than 40 mm apart: their sizes in the image will be hard to tell apart.\n');
end

% Planes of the domino tops for every level
cfgAll = cfg;
cfgAll.bank.levelsMM = levelsMM;
cfgAll.bank.sizeBias = 0;
planes = build_planes(tform, cameraParams, cfgAll);

% Relaxed size tolerance while measuring (the bias is what is being estimated)
cfgMeasure = cfgAll;
cfgMeasure.dominoTolMM = 30;

%% 1. Capture and measure the apparent size on every support
cam = camera_open(cameraParams.ImageSize);
camCleanup = onCleanup(@() camera_close(cam));

frames = cell(1, numel(levelsMM));
areaRatio = cell(1, numel(levelsMM));
for i = 1:numel(levelsMM)
    input(sprintf(['\nLevel %d/%d (+%.1f mm): lay 1-3 dominoes on this support in the LEFT half, ' ...
                   'robot out of view, then press ENTER... '], i, numel(levelsMM), levelsMM(i)), 's');
    img = camera_snapshot(cam, cameraParams);
    frames{i} = img;
    imgLeft = img(:, 1:floor(size(img, 2) / 2), :);

    d = detect_dominoes(imgLeft, 0, struct('levelMM', levelsMM(i), 'plane', planes.bank(i).plane), cfgMeasure);
    if isempty(d)
        error('No domino detected at level %.1f mm. Check lighting and that the pieces are in the left half.', levelsMM(i));
    end
    areaRatio{i} = arrayfun(@(x) (x.length_mm * x.width_mm) / (cfg.dominoLengthMM * cfg.dominoWidthMM), d);
    fprintf('  %d piece(s): apparent size %s x nominal (area ratio)\n', numel(d), mat2str(areaRatio{i}, 3));
end

%% 2. Size bias (linear) = sqrt of the mean area ratio - 1
allRatios = [areaRatio{:}];
sizeBias = sqrt(mean(allRatios)) - 1;
fprintf('\nApparent-size bias: %+.2f %% (spread %.2f %% in area).\n', 100 * sizeBias, 100 * std(allRatios));
if abs(sizeBias) > 0.08
    fprintf('[WARNING] Bias above 8 %%: check the threshold/lighting; the level test may be unreliable.\n');
end

%% 3. Self-check: does the vision system recognise every level with this bias?
cfgAll.bank.sizeBias = sizeBias;
nOK = 0;
nTot = 0;
minGap = Inf;
for i = 1:numel(levelsMM)
    imgLeft = frames{i}(:, 1:floor(size(frames{i}, 2) / 2), :);
    d = detect_dominoes(imgLeft, 0, planes.bank, cfgAll);
    for k = 1:numel(d)
        nTot = nTot + 1;
        ok = (d(k).levelMM == levelsMM(i)) && ~d(k).ambiguous;
        nOK = nOK + ok;
        minGap = min(minGap, d(k).levelGap);
        fprintf('  true +%.1f mm -> detected +%.1f mm (gap %.3f)%s\n', levelsMM(i), d(k).levelMM, ...
                d(k).levelGap, ternary(ok, '', '  <-- WRONG/AMBIGUOUS'));
    end
end
fprintf('Recognised %d of %d pieces; smallest level gap %.3f (ambiguity margin %.3f).\n', ...
        nOK, nTot, minGap, cfgAll.bank.ambiguityMargin);
if nOK < nTot
    fprintf(['[WARNING] Some pieces were not recognised unambiguously. Increase the separation between ' ...
             'supports, improve the lighting or repeat the capture.\n']);
end

%% 4. Save
bankLevelsMM = levelsMM;
bankSizeBias = sizeBias;
save(fullfile(calibDir, 'table_homography.mat'), 'bankLevelsMM', 'bankSizeBias', '-append');
disp('bankLevelsMM and bankSizeBias saved in calibration/table_homography.mat');

%% ----------------------------------------------------------------------
function out = ternary(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end
