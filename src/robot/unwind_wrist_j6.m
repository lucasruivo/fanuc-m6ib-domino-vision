function unwind_wrist_j6(robCOMM, j6Neutral, cfg)
% UNWIND_WRIST_J6 Rotates only joint 6 (in mid-air) back to its untwisted neutral angle.
    curJoints = Get_Joints(robCOMM);
    if isempty(curJoints) || numel(curJoints) ~= 6
        return;
    end
    if abs(curJoints(6) - j6Neutral) > 2.0
        fprintf('        [WRIST J6] Unwinding pneumatic hoses: %.1f deg -> %.1f deg\n', curJoints(6), j6Neutral);
        targetJoints = curJoints;
        targetJoints(6) = j6Neutral;
        move_joints_safe(robCOMM, targetJoints, cfg);
    end
end
