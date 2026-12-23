function retractOutOfView(robCOMM, retract, cfg)
% Moves the arm to the retract pose outside the camera view.
    liftVerticallyIfLow(robCOMM, cfg);
    c = retract.cart;
    moveCartAbsSafe(robCOMM, c(1), c(2), c(3), c(4), c(5), c(6), cfg.travelSpeed, cfg);
    if retract.useJoints
        moveJointsSafe(robCOMM, retract.joints, cfg);
    else
        unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    end
end

