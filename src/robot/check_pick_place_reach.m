function ok = check_pick_place_reach(robCOMM, X_pick, Y_pick, Z_pick, R_pick, X_place, Y_place, R_place, cfg)
% CHECK_PICK_PLACE_REACH Asks the Fanuc controller (Check_Pos) whether the pick poses (at the
%   height of the piece, Z_PICK) and the place poses on the table are reachable.
    if cfg.simulationMode || isempty(robCOMM)
        ok = true;
        return;
    end

    W = cfg.wVertical;
    P = cfg.pVertical;
    poses = [ X_pick,  Y_pick,  cfg.zSafe,  R_pick;
              X_pick,  Y_pick,  Z_pick,     R_pick;
              X_place, Y_place, cfg.zSafe,  R_place;
              X_place, Y_place, cfg.zPlace, R_place ];

    ok = true;
    for k = 1:size(poses, 1)
        st = strtrim(Check_Pos(robCOMM, poses(k, 1), poses(k, 2), poses(k, 3), W, P, poses(k, 4)));
        if isempty(st) || contains(st, 'NOK', 'IgnoreCase', true)
            ok = false;
            return;
        end
    end
end
