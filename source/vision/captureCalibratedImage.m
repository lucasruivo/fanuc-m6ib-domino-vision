function img = captureCalibratedImage(cameraParams, ~)
% Captures an undistorted frame from the USB camera.
    if ispc
        vid = videoinput('winvideo', 1, 'YUY2_640x480');
        set(vid, 'ReturnedColorspace', 'rgb');
        imgRaw = getsnapshot(vid);
        delete(vid);
    else
        cams = webcamlist;
        idxUSB = find(~contains(cams, 'FaceTime', 'IgnoreCase', true), 1);
        camName = cams{idxUSB};
        cam = webcam(camName);
        pause(0.5);
        % Discard warmup frames
        for k = 1:3
            imgRaw = snapshot(cam); %#ok<NASGU>
        end
        imgRaw = snapshot(cam);
        clear cam;
    end

    img = undistortImage(imgRaw, cameraParams);
end

