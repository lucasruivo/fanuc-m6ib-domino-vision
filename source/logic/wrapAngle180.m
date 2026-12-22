function a = wrapAngle180(ang)
% WRAPANGLE180 Wraps an angle in degrees into [-180, 180).
    a = mod(ang + 180.0, 360.0) - 180.0;
end

