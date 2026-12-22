function moveCartAbsSafe(robCOMM, x, y, z, w, p, r, vel, cfg, tolMM)
% MOVECARTABSSAFE Flushes stale TCP bytes, executes 16-arg Mov_Cart_Abs, waits for controller
% acknowledgment, and blocks until Get_Cart_Abs confirms the robot physically reached (X,Y,Z,R)
% and stopped moving (handles asynchronous RobCOMM replies such as 'Moving...1').
%   tolMM (optional): XYZ arrival tolerance in mm; defaults to cfg.arrivalTolMM.
    if nargin < 10 || isempty(tolMM)
        tolMM = cfg.arrivalTolMM;
    end

    flushTCPBuffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) was rejected or timed out.', x, y, z);
    end
    confirmCartesianArrival(robCOMM, [x, y, z], r, tolMM, cfg);
end

function confirmCartesianArrival(robCOMM, targetXYZ, targetR, tolMM, cfg)
% Polls Get_Cart_Abs up to cfg.moveTimeoutSec until the TCP physically reaches targetXYZ
% (within tolMM) and targetR (within cfg.arrivalAngleTolDeg) and settles stationary.
    t0 = tic;
    lastLog = -2.0;
    prevXYZ = [];
    prevR = [];
    settledCount = 0;
    errXYZ = inf;
    errR = inf;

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

            if errXYZ <= tolMM && errR <= cfg.arrivalAngleTolDeg && ...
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

    error('domino_game:ArrivalNotConfirmed', ...
          'TCP did not reach (%.1f, %.1f, %.1f) R=%.1f deg within %.0f s (last error %.1f mm, %.1f deg).', ...
          targetXYZ(1), targetXYZ(2), targetXYZ(3), targetR, cfg.moveTimeoutSec, errXYZ, errR);
end
