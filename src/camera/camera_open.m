function cam = camera_open(imageSize, varargin)
% CAMERA_OPEN Opens the external USB camera once and keeps it open between turns.
%   cam = camera_open(imageSize)             imageSize = [height width] (e.g. cameraParams.ImageSize)
%   cam = camera_open([], 'Image', img)      static image source (offline tests / simulation)
%   cam = camera_open([], 'Image', img, 'Undistorted', true)   static image that is already undistorted
%   cam = camera_open([], 'Source', @() frame, 'Undistorted', true)   frames from a callback (tests)
%
%   Returns a struct with fields kind ('winvideo' | 'webcam' | 'static' | 'callback'), handle,
%   imageSize. Release it with camera_close.
    p = inputParser;
    addParameter(p, 'Image', []);
    addParameter(p, 'Undistorted', false);
    addParameter(p, 'Source', []);
    parse(p, varargin{:});
    staticImg = p.Results.Image;

    cam = struct('kind', '', 'handle', [], 'imageSize', [], 'image', [], 'undistorted', false);

    if ~isempty(p.Results.Source)
        cam.kind = 'callback';
        cam.handle = p.Results.Source;
        cam.undistorted = p.Results.Undistorted;
        return;
    end

    if ~isempty(staticImg)
        cam.kind = 'static';
        cam.image = staticImg;
        cam.undistorted = p.Results.Undistorted;
        cam.imageSize = [size(staticImg, 1), size(staticImg, 2)];
        return;
    end

    if nargin < 1 || isempty(imageSize)
        imageSize = [];
    end

    if ispc
        if isempty(imageSize)
            fmt = 'YUY2_640x480';
        else
            fmt = sprintf('YUY2_%dx%d', imageSize(2), imageSize(1));
        end
        vid = videoinput('winvideo', 1, fmt);
        set(vid, 'ReturnedColorspace', 'rgb');
        cam.kind = 'winvideo';
        cam.handle = vid;
    else
        names = webcamlist;
        idx = find(~contains(names, 'FaceTime', 'IgnoreCase', true), 1);
        if isempty(idx)
            error('camera_open:NoUSBCamera', ...
                  'No external USB camera found (webcamlist = %s).', strjoin(names, ', '));
        end
        c = webcam(names{idx});
        if ~isempty(imageSize)
            try
                c.Resolution = sprintf('%dx%d', imageSize(2), imageSize(1));
            catch
                warning('camera_open:Resolution', ...
                        'Could not set resolution %dx%d; using the camera default.', ...
                        imageSize(2), imageSize(1));
            end
        end
        pause(0.5);
        for k = 1:3          % discard warm-up frames (exposure stabilisation)
            snapshot(c);
        end
        cam.kind = 'webcam';
        cam.handle = c;
    end
    cam.imageSize = imageSize;
end
