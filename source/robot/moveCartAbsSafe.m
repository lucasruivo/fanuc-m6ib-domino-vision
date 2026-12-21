function moveCartAbsSafe(robCOMM, x, y, z, w, p, r, vel, cfg)
% MOVECARTABSSAFE Flushes stale TCP bytes, executes 16-arg Mov_Cart_Abs, waits for controller
% acknowledgment, and blocks until Get_Cart_Abs confirms the robot physically reached (X,Y,Z,R)
% and stopped moving (handles asynchronous RobCOMM replies such as 'Moving...1').
    flushTCPBuffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) was rejected or timed out.', x, y, z);
    end
    confirmCartesianArrival(robCOMM, [x, y, z], r, cfg);
end

function confirmCartesianArrival(robCOMM, targetXYZ, targetR, cfg)
% Polls Get_Cart_Abs up to cfg.moveTimeoutSec until the TCP physically reaches targetXYZ
% and targetR and remains stationary across consecutive readings.
    t0 = tic;
    lastLog = -2.0;
    prevXYZ = [];
    prevR = [];
    settledCount = 0;

    while toc(t0) < cfg.moveTimeoutSec
        pos = Get_Cart_Abs(robCOMM);
        if ~isempty(pos) && size(pos, 1) >= 2
            xyz = pos(1, 1:3);
            rActual = pos(2, 3);

            errXYZ = norm(xyz - targetXYZ);
            errR   = abs(wrapAngle180(rActual - targetR));

            if ~isempty(prevXYZ)
                deltaXYZ = norm(xyz - prevXYZ);
                deltaR   = abs(wrapAngle180(rActual - prevR));
            else
                deltaXYZ = inf;
                deltaR   = inf;
            end

            if errXYZ <= cfg.arrivalTolMM && errR <= cfg.arrivalAngleTolDeg && ...
               deltaXYZ < 0.5 && deltaR < 0.5
                settledCount = settledCount + 1;
                if settledCount >= 2
                    return;
                end
            else
                settledCount = 0;
            end

            elapsed = toc(t0);
            if elapsed - lastLog >= 2.0
                fprintf('        [ROBOT] Moving to (%.1f, %.1f, %.1f) R=%.1f deg | rem: %.1f mm, %.1f deg\n', ...
                        targetXYZ(1), targetXYZ(2), targetXYZ(3), targetR, errXYZ, errR);
                lastLog = elapsed;
            end

            prevXYZ = xyz;
            prevR   = rActual;
        end
        pause(0.15);
    end

    error('domino_game:CartArrivalTimeout', ...
          'Timeout (%.0f s) waiting for robot to physically reach (%.1f, %.1f, %.1f) R=%.1f deg.', ...
          cfg.moveTimeoutSec, targetXYZ(1), targetXYZ(2), targetXYZ(3), targetR);
end
