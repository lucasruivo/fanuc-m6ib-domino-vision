function executePickAndPlaceFanuc(robCOMM, movePlan, retract, cfg)
% EXECUTEPICKANDPLACEFANUC Executes a safe portal (inverted-U) Pick & Place trajectory:
%   - Always rises vertically to Z_safe before any horizontal travel;
%   - Positions directly above target at Z_safe before descending vertically;
%   - Confirms physical arrival via Get_Cart_Abs before actuating the gripper;
%   - Unwinds J6 back to j6Neutral in mid-air after releasing the piece.
    W = cfg.wVertical;
    P = cfg.pVertical;

    liftVerticallyIfLow(robCOMM, cfg);

    % --- 1. PICK (Left Half) ---
    Gripper_Open(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.travelSpeed,   cfg);
    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zPick, W, P, movePlan.R_pick, cfg.approachSpeed, cfg, cfg.grabArrivalTolMM);
    pause(0.3);   % let the arm settle before closing the gripper

    Gripper_Close(robCOMM, 1);
    pause(cfg.gripperPauseSec);

    moveCartAbsSafe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);

    % --- 2. PLACE (Right Half) ---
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

    % --- 3. UNWIND J6 PNEUMATIC HOSES & RETRACT OUT OF CAMERA FOV ---
    unwindWristJ6(robCOMM, retract.j6Neutral, cfg);
    retractOutOfView(robCOMM, retract, cfg);
end

