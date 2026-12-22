function unwindWristJ6(robCOMM, j6Neutral, cfg)
% UNWINDWRISTJ6 Rotates only Joint 6 in mid-air (at Z_safe) back to its untwisted neutral angle.
    curJoints = Get_Joints(robCOMM);
    if isempty(curJoints) || numel(curJoints) ~= 6
        return;
    end
    if abs(curJoints(6) - j6Neutral) > 2.0
        fprintf('        [WRIST J6] Unwinding pneumatic hoses: %.1f deg -> %.1f deg\n', curJoints(6), j6Neutral);
        targetJoints = curJoints;
        targetJoints(6) = j6Neutral;
        moveJointsSafe(robCOMM, targetJoints, cfg);
    end
end

