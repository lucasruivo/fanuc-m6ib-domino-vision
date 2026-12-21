function execute_pick_and_place(robCOMM, movePlan, retract, cfg)
% EXECUTE_PICK_AND_PLACE Safe portal (inverted-U) Pick & Place between two planes:
%   pick at the height of the piece (movePlan.Z_pick = cfg.zPick + support level) and
%   place on the table (cfg.zPlace).
%   - Always rises vertically to Z_safe before any horizontal travel;
%   - Positions directly above the target at Z_safe before descending vertically;
%   - Confirms physical arrival (Get_Cart_Abs) before every gripper actuation;
%   - Unwinds J6 in mid-air after releasing the piece and retracts out of view.
    W = cfg.wVertical;
    P = cfg.pVertical;
    g = cfg.gripperRobotId;

    lift_vertically_if_low(robCOMM, cfg);

    % --- 1. PICK (bank, at the height of the piece) ---
    Gripper_Open(robCOMM, g);
    pause(cfg.gripperPauseSec);

    move_cart_abs_safe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.travelSpeed,   cfg);
    move_cart_abs_safe(robCOMM, movePlan.X_pick, movePlan.Y_pick, movePlan.Z_pick, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);
    pause(0.2);

    Gripper_Close(robCOMM, g);
    pause(cfg.gripperPauseSec);

    move_cart_abs_safe(robCOMM, movePlan.X_pick, movePlan.Y_pick, cfg.zSafe, W, P, movePlan.R_pick, cfg.approachSpeed, cfg);

    % --- 2. PLACE (assembly board, table plane) ---
    if movePlan.useWaypointRBase
        xMid = 0.5 * (movePlan.X_pick + movePlan.X_place);
        yMid = 0.5 * (movePlan.Y_pick + movePlan.Y_place);
        move_cart_abs_safe(robCOMM, xMid, yMid, cfg.zSafe, W, P, cfg.rBase, cfg.travelSpeed, cfg);
    end

    move_cart_abs_safe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.travelSpeed,   cfg);
    move_cart_abs_safe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zPlace, W, P, movePlan.R_place, cfg.approachSpeed, cfg);
    pause(0.2);

    Gripper_Open(robCOMM, g);
    pause(cfg.gripperPauseSec);

    move_cart_abs_safe(robCOMM, movePlan.X_place, movePlan.Y_place, cfg.zSafe,  W, P, movePlan.R_place, cfg.approachSpeed, cfg);

    % --- 3. UNWIND J6 HOSES AND RETRACT OUT OF THE CAMERA FIELD OF VIEW ---
    unwind_wrist_j6(robCOMM, retract.j6Neutral, cfg);
    retract_out_of_view(robCOMM, retract, cfg);
end
