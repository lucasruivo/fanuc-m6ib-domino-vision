function executePickAndPlaceFanuc(robCOMM, movePlan, retract, cfg)
% Executes pick-and-place trajectory between bank and board.
    W = cfg.wVertical;
    P = cfg.pVertical;

    liftVerticallyIfLow(robCOMM, cfg);

    % 1. Pick
    Gripper_Open(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.travelSpeed,   cfg);
    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zPick, W, P, movePlan.R_pick, cfg.approachSpeed, cfg, cfg.grabArrivalTolMM);
    pause(0.3);

    Gripper_Close(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);

    % 2. Place
    if movePlan.useWaypointRBase
        xMid = 0.5 * (movePlan.X_pick + movePlan.X_place);
        yMid = 0.5 * (movePlan.Y_pick + movePlan.Y_place);
        moveCartAbsSafe(robCOMM, xMid, yMid, cfg.zSafe, W, P, cfg.rBase, cfg.travelSpeed, cfg);
    end

    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.travelSpeed,   cfg);
    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zPlace, W, P, movePlan.R_place, cfg.approachSpeed, cfg, cfg.grabArrivalTolMM);
    pause(0.3);

    Gripper_Open(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.approachSpeed, cfg);

    % 3. Unwind wrist and retract
    unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    retractOutOfView(robCOMM, retract, cfg);
end

