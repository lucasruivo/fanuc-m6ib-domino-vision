%% compute_table_homography.m
% Step 3: computes the projective homography (pixels -> robot world mm) of the TABLE plane
% and saves table_homography.mat with the calibrated heights and gripper orientation.
%
% The game derives the maps for the domino-top planes (table and every bank support level)
% from this single table homography plus the camera intrinsics, so only table-plane points
% are needed here. Report the quality honestly:
%   - fit residual : meaningless with exactly 4 points (a projective map fits them exactly);
%   - validation   : error on corners that were NOT used in the fit  <- the real accuracy;
%   - coverage     : bounding box of the calibrated area vs the working area.

clear; clc;

calibDir = fileparts(mfilename('fullpath'));
load(fullfile(calibDir, 'camera_calib.mat'), 'cameraParams');
S = load(fullfile(calibDir, 'temp_checkerboard_corners.mat'));   % imagePoints, boardSize
imagePoints = S.imagePoints;
nRows = S.boardSize(1) - 1;
nCols = S.boardSize(2) - 1;

%% USER INPUT 1: checkerboard corners touched with the gripper, as [row col X Y] (mm)
%  row/col = corner index printed by detect_table_corners.m; Inf = last row / last column.
%  The robot X/Y below MUST be measured with the board exactly where detect_table_corners.m
%  photographed it. Replace every NaN; the script refuses to run until you do.
fitPoints = [
    1    1    691.823 73.765;     % P1
    Inf  1    686.435 -114.975;     % P2
    1    Inf  872.232 74.130;     % P3
    Inf  Inf  876.835 -115.177      % P4
];

% (Values of the first calibration, board position no longer known: P1 703.817 -43.472,
%  P2 703.819 -185.001, P3 849.735 -40.780, P4 852.039 -183.612. Do NOT reuse them.)

%% USER INPUT 2: extra corners touched ONLY to validate the result, as [row col X Y]
%  Pick corners far from P1..P4 (e.g. the board centre). Leave empty to skip (unvalidated!).
validationPoints = [
    4  4  773.349  -19.478;
    ];
%% USER INPUT 3: workspace points from pick_workspace_points.m (robot [X Y] mm, same order)
extraPointsRobot = zeros(0, 2);
%% USER INPUT 4: heights and orientation read from the Teach Pendant
Z_domino_top = 107.771;   % Z when touching the top of a domino lying on the table (mm)
W_vertical   = 179.223;   % vertical gripper W (deg)
P_vertical   =  -0.390;   % vertical gripper P (deg)
R_base       = -88.967;   % neutral gripper base R (deg)

Z_safe = Z_domino_top + 60;   % minimum safe travel height (the game raises it above the highest bank level)
Z_pick = Z_domino_top - 15;   % gripper closing height on a domino (mm)

%% 1. Gather the correspondences (pixel <-> robot)
if any(isnan(fitPoints(:)))
    error(['fitPoints still contains NaN: touch P1..P4 with the gripper (board where ' ...
           'detect_table_corners.m photographed it) and fill in their robot X/Y.']);
end
[fitPx, fitRobot] = resolve_corner_points(fitPoints, imagePoints, nRows, nCols);

extraPx = zeros(0, 2);
wsFile = fullfile(calibDir, 'temp_workspace_points.mat');
if ~isempty(extraPointsRobot)
    if ~isfile(wsFile)
        error('extraPointsRobot is filled but %s does not exist. Run pick_workspace_points.m first.', wsFile);
    end
    W = load(wsFile);
    extraPx = W.ptsPx;
    if size(extraPx, 1) ~= size(extraPointsRobot, 1)
        error('pick_workspace_points saved %d points but extraPointsRobot has %d rows.', ...
              size(extraPx, 1), size(extraPointsRobot, 1));
    end
end

ptsImageAll = [fitPx; extraPx];
ptsRobotAll = [fitRobot; extraPointsRobot];
if size(ptsImageAll, 1) < 4
    error('At least 4 point correspondences are required.');
end

%% 2. Fit the projective transform (least squares when more than 4 points)
tform = fitgeotform2d(ptsImageAll, ptsRobotAll, 'projective');

fitErr = sqrt(sum((transformPointsForward(tform, ptsImageAll) - ptsRobotAll).^2, 2));
rmsFit = sqrt(mean(fitErr.^2));
if size(ptsImageAll, 1) == 4
    fprintf('Fit residual: %.3f mm (EXACT with 4 points: not a validation).\n', rmsFit);
else
    fprintf('Fit residual over %d points: RMS %.2f mm, max %.2f mm.\n', ...
            size(ptsImageAll, 1), rmsFit, max(fitErr));
end

%% 3. Independent validation on points not used in the fit
rmsValidation = NaN;
if isempty(validationPoints)
    fprintf('[WARNING] No validation points: accuracy is UNVERIFIED. Touch 3-4 extra corners and fill validationPoints.\n');
else
    [valPx, valRobot] = resolve_corner_points(validationPoints, imagePoints, nRows, nCols);
    valErr = sqrt(sum((transformPointsForward(tform, valPx) - valRobot).^2, 2));
    rmsValidation = sqrt(mean(valErr.^2));
    fprintf('Validation on %d independent points: RMS %.2f mm, max %.2f mm.\n', ...
            numel(valErr), rmsValidation, max(valErr));
    if max(valErr) > 3
        fprintf('[WARNING] Validation error above 3 mm: recheck the touched points or add workspace points.\n');
    end
end

%% 4. Coverage of the calibrated area
fprintf('Calibrated area: X %.0f..%.0f mm, Y %.0f..%.0f mm.\n', ...
        min(ptsRobotAll(:, 1)), max(ptsRobotAll(:, 1)), min(ptsRobotAll(:, 2)), max(ptsRobotAll(:, 2)));
fprintf(['Make sure the bank and the assembly board lie inside (or close to) this area; ' ...
         'otherwise add table crosses with pick_workspace_points.m.\n']);

save(fullfile(calibDir, 'table_homography.mat'), 'tform', 'cameraParams', ...
     'Z_domino_top', 'Z_safe', 'Z_pick', ...
     'W_vertical', 'P_vertical', 'R_base', ...
     'ptsImageAll', 'ptsRobotAll', 'rmsFit', 'rmsValidation');
disp('File "calibration/table_homography.mat" saved successfully!');

%% ----------------------------------------------------------------------
function [px, robot] = resolve_corner_points(points, imagePoints, nRows, nCols)
% Converts rows [row col X Y] (Inf = last) into pixel positions and robot XY.
    n = size(points, 1);
    px = zeros(n, 2);
    robot = points(:, 3:4);
    for k = 1:n
        r = points(k, 1);
        c = points(k, 2);
        if isinf(r), r = nRows; end
        if isinf(c), c = nCols; end
        if r < 1 || r > nRows || c < 1 || c > nCols
            error('Corner [%g %g] is outside the %d x %d inner grid.', r, c, nRows, nCols);
        end
        px(k, :) = imagePoints((c - 1) * nRows + r, :);
    end
end
