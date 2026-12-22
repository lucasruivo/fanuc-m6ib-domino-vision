function [cameraParams, tform, tableData] = load_calibrations(repoDir)
% LOAD_CALIBRATIONS Loads calibration/camera_calib.mat and calibration/table_homography.mat.
%   tform      : projective transform (pixels -> robot world mm) of the TABLE plane.
%   tableData  : full content of table_homography.mat (heights, W/P/R, calibration points...).
    camPath   = fullfile(repoDir, 'calibration', 'camera_calib.mat');
    tablePath = fullfile(repoDir, 'calibration', 'table_homography.mat');

    if ~isfile(camPath)
        error('domino_game:MissingFile', 'File not found: %s', camPath);
    end
    if ~isfile(tablePath)
        error('domino_game:MissingFile', 'File not found: %s', tablePath);
    end

    camData   = load(camPath);
    tableData = load(tablePath);

    if isfield(camData, 'cameraParams')
        cameraParams = camData.cameraParams;
    elseif isfield(tableData, 'cameraParams')
        cameraParams = tableData.cameraParams;
    else
        error('domino_game:MissingVariable', 'Variable cameraParams not found in camera_calib.mat.');
    end

    if ~isfield(tableData, 'tform')
        error('domino_game:MissingVariable', 'Variable tform not found in table_homography.mat.');
    end
    tform = tableData.tform;
end
