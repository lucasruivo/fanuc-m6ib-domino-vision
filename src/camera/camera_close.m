function camera_close(cam)
% CAMERA_CLOSE Releases the camera opened with camera_open (safe to call twice).
    try
        if isstruct(cam) && isfield(cam, 'handle') && ~isempty(cam.handle) && ...
           ~isa(cam.handle, 'function_handle') && isvalid(cam.handle)
            delete(cam.handle);
        end
    catch
        % Nothing else to do: the device is released when MATLAB clears the object.
    end
end
