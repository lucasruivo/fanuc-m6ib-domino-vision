function a = wrapAngle180(ang)
% Wraps angle (deg) to [-180, 180).
    a = mod(ang + 180.0, 360.0) - 180.0;
end

