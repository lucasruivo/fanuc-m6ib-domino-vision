function retract_out_of_view(robCOMM, retract, cfg)
% RETRACT_OUT_OF_VIEW Retracts at a safe altitude (>= Z_safe) outside the camera field
%   of view and resets J6.
    lift_vertically_if_low(robCOMM, cfg);
    c = retract.cart;
    move_cart_abs_safe(robCOMM, c(1), c(2), c(3), c(4), c(5), c(6), cfg.travelSpeed, cfg);
    if retract.useJoints
        move_joints_safe(robCOMM, retract.joints, cfg);
    else
        unwind_wrist_j6(robCOMM, retract.j6Neutral, cfg);
    end
end
