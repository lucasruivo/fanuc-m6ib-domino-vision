function ok = is_in_calibrated_area(xyMM, calibPointsMM, marginMM)
% IS_IN_CALIBRATED_AREA True when XYMM lies inside the convex hull of the robot points
%   used to fit the homography, enlarged by MARGINMM. The projective map is only
%   trustworthy where it is interpolated, so positions outside should be flagged.
%   Returns true (unknown) when no calibration points are available.
    ok = true(size(xyMM, 1), 1);
    if isempty(calibPointsMM) || size(calibPointsMM, 1) < 3
        return;
    end
    try
        k  = convhull(calibPointsMM(:, 1), calibPointsMM(:, 2));
        ps = polyshape(calibPointsMM(k, 1), calibPointsMM(k, 2));
        ps = polybuffer(ps, marginMM);
        ok = isinterior(ps, xyMM(:, 1), xyMM(:, 2));
    catch
        ok = true(size(xyMM, 1), 1);    % degenerate point set (e.g. collinear)
    end
end
