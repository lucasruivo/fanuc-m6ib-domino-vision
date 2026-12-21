function a = wrap_angle_180(ang)
% WRAP_ANGLE_180 Wraps an angle in degrees to [-180, 180).
    a = mod(ang + 180.0, 360.0) - 180.0;
end
