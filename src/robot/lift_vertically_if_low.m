function lift_vertically_if_low(robCOMM, cfg)
% LIFT_VERTICALLY_IF_LOW Lifts purely vertically to Z_safe if the tool is below it.
    curPos = Get_Cart_Abs(robCOMM);
    if ~isempty(curPos) && size(curPos, 1) >= 2 && curPos(1, 3) < (cfg.zSafe - 2.0)
        move_cart_abs_safe(robCOMM, curPos(1, 1), curPos(1, 2), cfg.zSafe, ...
                           curPos(2, 1), curPos(2, 2), curPos(2, 3), cfg.approachSpeed, cfg);
    end
end
