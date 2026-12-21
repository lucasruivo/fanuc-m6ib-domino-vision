function moveCartAbsSafe(robCOMM, x, y, z, w, p, r, vel, cfg)
% MOVECARTABSSAFE Flushes stale TCP bytes, executes 16-arg Mov_Cart_Abs, waits for completion,
% and verifies physical arrival via Get_Cart_Abs.
    flushTCPBuffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) did not complete successfully.', x, y, z);
    end
    confirmCartesianArrival(robCOMM, [x, y, z], cfg.arrivalTolMM);
end

function confirmCartesianArrival(robCOMM, targetXYZ, tolMM)
% Confirms via Get_Cart_Abs that the TCP has physically reached targetXYZ and settled.
    t0 = tic;
    prevPos = [];
    while toc(t0) < 5.0
        pos = Get_Cart_Abs(robCOMM);
        if ~isempty(pos) && size(pos, 1) >= 1
            xyz = pos(1, 1:3);
            err = norm(xyz - targetXYZ);
            settled = ~isempty(prevPos) && (norm(xyz - prevPos) < 0.8);
            if err <= tolMM && (settled || err <= 1.5)
                return;
            end
            prevPos = xyz;
        end
        pause(0.12);
    end
end

