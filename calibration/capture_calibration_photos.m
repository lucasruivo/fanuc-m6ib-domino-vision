%% capture_calibration_photos.m
% Step 1: captures checkerboard photos for the intrinsic camera calibration
% (MATLAB Camera Calibrator app). Saves calibration/calibration_photos/calib_XX.png.
%
% imageSize must be the resolution used later by the game ([height width]); the game
% refuses frames whose size differs from cameraParams.ImageSize.

clear; clc; close all;

imageSize = [960 1280];   % [height width] of the current calibration (camera_calib.mat)

calibDir = fileparts(mfilename('fullpath'));
repoDir  = fileparts(calibDir);
addpath(genpath(fullfile(repoDir, 'src')));

outDir = fullfile(calibDir, 'calibration_photos');
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

cam = camera_open(imageSize);
camCleanup = onCleanup(@() camera_close(cam));

% Fixed exposure keeps the photos consistent
h = cam.handle;
if strcmp(cam.kind, 'winvideo')
    src = getselectedsource(h);
    if isprop(src, 'ExposureMode'), src.ExposureMode = 'manual'; end
    if isprop(src, 'Exposure'),     src.Exposure = -6; end
    if isprop(src, 'Brightness'),   src.Brightness = 100; end
else
    if isprop(h, 'ExposureMode'), h.ExposureMode = 'manual'; end
    if isprop(h, 'Exposure'),     h.Exposure = -6; end
    if isprop(h, 'Brightness'),   h.Brightness = 80; end
end
preview(h);

disp('=== INTRINSIC CAMERA CALIBRATION CAPTURE ===');
disp('Place the checkerboard at multiple positions and tilt angles on the table.');
disp('Press [ENTER] to save a photo, or type "q" + [ENTER] to finish.');

count = 0;
while true
    resp = input(sprintf('Photo #%d -> Press ENTER to capture (or "q" to quit): ', count + 1), 's');
    if strcmpi(strtrim(resp), 'q')
        break;
    end

    img = camera_snapshot(cam);
    count = count + 1;
    filePath = fullfile(outDir, sprintf('calib_%02d.png', count));
    imwrite(img, filePath);
    fprintf('Saved: %s\n', filePath);
end

closePreview(h);
fprintf('Capture complete! Total photos saved: %d\n', count);
