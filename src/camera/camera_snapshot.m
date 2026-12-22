function img = camera_snapshot(cam, cameraParams)
% CAMERA_SNAPSHOT Grabs one frame; with cameraParams it is checked against the
%   calibrated resolution and undistorted.
    switch cam.kind
        case 'static'
            imgRaw = cam.image;
        case 'callback'
            imgRaw = cam.handle();
        case 'winvideo'
            imgRaw = getsnapshot(cam.handle);
        case 'webcam'
            snapshot(cam.handle);              % drop a possibly stale buffered frame
            imgRaw = snapshot(cam.handle);
        otherwise
            error('camera_snapshot:BadCamera', 'Unknown camera kind "%s".', cam.kind);
    end

    if nargin < 2 || isempty(cameraParams)
        img = imgRaw;
        return;
    end

    expected = cameraParams.ImageSize;   % [height width]
    if size(imgRaw, 1) ~= expected(1) || size(imgRaw, 2) ~= expected(2)
        error('camera_snapshot:ResolutionMismatch', ...
              ['Camera frame is %dx%d but the calibration was made at %dx%d. ' ...
               'Set the camera resolution to the calibrated one or recalibrate.'], ...
              size(imgRaw, 2), size(imgRaw, 1), expected(2), expected(1));
    end
    if any(strcmp(cam.kind, {'static', 'callback'})) && cam.undistorted
        img = imgRaw;                      % already free of lens distortion
    else
        img = undistortImage(imgRaw, cameraParams);
    end
end
