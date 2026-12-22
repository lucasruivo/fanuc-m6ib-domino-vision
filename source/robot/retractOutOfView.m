function retractOutOfView(robCOMM, retract, cfg)
% RETRACTOUTOFVIEW Retracts horizontally at high safe altitude (>= Z_safe) outside camera FOV and resets J6.
    liftVerticallyIfLow(robCOMM, cfg);
    c = retract.cart;
    moveCartAbsSafe(robCOMM, c(1), c(2), c(3), c(4), c(5), c(6), cfg.travelSpeed, cfg);
    if retract.useJoints
        moveJointsSafe(robCOMM, retract.joints, cfg);
    else
        unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    end
end

