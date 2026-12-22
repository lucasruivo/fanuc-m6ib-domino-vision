function [R_pick, R_place, useWaypointRBase] = compute_gripper_angles(pickWorldAngle, placeWorldAngle, cfg)
% COMPUTE_GRIPPER_ANGLES Chooses between the 0-deg and 180-deg symmetric grips so the
%   cumulative J6 wrist twist stays minimal (protects the pneumatic hoses).
%   useWaypointRBase is true when a mid-flight R_base reset is needed to stay under 170 deg.
    R1_a = wrap_angle_180(cfg.rBase + pickWorldAngle  + cfg.gripperAngleOffsetDeg);
    R2_a = wrap_angle_180(cfg.rBase + placeWorldAngle + cfg.gripperAngleOffsetDeg);

    R1_b = wrap_angle_180(R1_a + 180.0);
    R2_b = wrap_angle_180(R2_a + 180.0);

    d1_a = wrap_angle_180(R1_a - cfg.rBase);
    d2_a = wrap_angle_180(R2_a - R1_a);
    costA = max(abs(d1_a), abs(d1_a + d2_a));

    d1_b = wrap_angle_180(R1_b - cfg.rBase);
    d2_b = wrap_angle_180(R2_b - R1_b);
    costB = max(abs(d1_b), abs(d1_b + d2_b));

    if costA <= costB
        R_pick  = R1_a;
        R_place = R2_a;
        cumTwist = abs(d1_a + d2_a);
    else
        R_pick  = R1_b;
        R_place = R2_b;
        cumTwist = abs(d1_b + d2_b);
    end

    useWaypointRBase = (cumTwist > 170.0);
end
