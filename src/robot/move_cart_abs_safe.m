function move_cart_abs_safe(robCOMM, x, y, z, w, p, r, vel, cfg)
% MOVE_CART_ABS_SAFE Flushes stale TCP bytes, sends a 16-argument Mov_Cart_Abs, waits for
%   completion and verifies the physical arrival via Get_Cart_Abs.
    flush_tcp_buffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) did not complete successfully.', x, y, z);
    end
    confirm_cartesian_arrival(robCOMM, [x, y, z], cfg.arrivalTolMM);
end
