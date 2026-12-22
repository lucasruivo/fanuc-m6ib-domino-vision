function [cameraParams, tform, tableData] = loadCalibrations(repoDir)
% LOADCALIBRATIONS Loads calibration/camera_calib.mat and calibration/table_homography.mat.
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

