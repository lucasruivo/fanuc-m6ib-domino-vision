% Tests pixel-to-mm conversion on a single detected domino.

clear; clc; close all;

repoDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(repoDir), repoDir = pwd; end
load(fullfile(repoDir, 'calibration', 'table_homography.mat'));

% Capture undistorted frame
if ispc
    vid = videoinput('winvideo', 1, 'YUY2_640x480');
    set(vid, 'ReturnedColorspace', 'rgb');
    img = getsnapshot(vid);
    delete(vid);
else
    cams = webcamlist;
    idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
    cam = webcam(cams{idxUSB});
    pause(0.5);
    img = snapshot(cam);
    clear cam;
end
imgUndistorted = undistortImage(img, cameraParams);

% Segment domino
gray = rgb2gray(imgUndistorted);
bwSolid = imfill(gray > 150, 'holes');
props = regionprops(bwSolid, 'Centroid', 'Orientation', 'Area', 'MajorAxisLength', 'MinorAxisLength');

% Filter by area and aspect ratio
valid = false(size(props));
for k = 1:numel(props)
    ratio = props(k).MajorAxisLength / max(props(k).MinorAxisLength, 1);
    if props(k).Area > 200 && props(k).Area < 3000 && ratio > 1.4 && ratio < 2.6
        valid(k) = true;
    end
end
props = props(valid);

if isempty(props)
    error('No domino detected in image!');
end

% Convert centroid to robot coordinates (mm)
u = props(1).Centroid(1);
v = props(1).Centroid(2);
imgAngle = props(1).Orientation;
[X_target, Y_target] = transformPointsForward(tform, u, v);

figure('Name', 'Pixel-to-mm Test');
imshow(imgUndistorted); hold on;
plot(u, v, 'g+', 'MarkerSize', 15, 'LineWidth', 2);
title(sprintf('Target -> X: %.1f mm | Y: %.1f mm | Img Angle: %.1f deg', X_target, Y_target, imgAngle));

fprintf('Domino #1 -> Robot: X = %.2f mm, Y = %.2f mm, Img Angle = %.1f deg\n', X_target, Y_target, imgAngle);
