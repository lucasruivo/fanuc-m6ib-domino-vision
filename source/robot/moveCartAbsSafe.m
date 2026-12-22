function moveCartAbsSafe(robCOMM, x, y, z, w, p, r, vel, cfg, tolMM)
% MOVECARTABSSAFE Flushes stale TCP bytes, executes 16-arg Mov_Cart_Abs, waits for completion,
% and verifies physical arrival via Get_Cart_Abs. Raises an error if the TCP never reaches the
% target, so that the gripper is never actuated before the arm is really in position.
%   tolMM (optional): arrival tolerance; defaults to cfg.arrivalTolMM.
    if nargin < 10 || isempty(tolMM)
        tolMM = cfg.arrivalTolMM;
    end
    flushTCPBuffer(robCOMM);
    Mov_Cart_Abs(robCOMM, x, y, z, w, p, r, 0, 1, 1, 0, 0, 0, 1, vel, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:CartMoveFailed', ...
              'Cartesian move to (%.1f, %.1f, %.1f) did not complete successfully.', x, y, z);
    end
    confirmCartesianArrival(robCOMM, [x, y, z], tolMM, cfg.moveTimeoutSec);
end

function confirmCartesianArrival(robCOMM, targetXYZ, tolMM, timeoutSec)
% Waits until Get_Cart_Abs reports the TCP within tolMM of targetXYZ and stopped moving.
% Errors out on timeout (the old version returned silently after 5 s, which let the gripper
% close while the arm was still descending at low speed override).
    t0 = tic;
    prevPos = [];
    err = Inf;
    while toc(t0) < timeoutSec
        pos = Get_Cart_Abs(robCOMM);
        if ~isempty(pos) && size(pos, 1) >= 1
            xyz = pos(1, 1:3);
            err = norm(xyz - targetXYZ);
            settled = ~isempty(prevPos) && (norm(xyz - prevPos) < 0.5);
            if err <= tolMM && settled
                return;
            end
            prevPos = xyz;
        end
        pause(0.15);
    end
    error('domino_game:ArrivalNotConfirmed', ...
          'TCP did not reach (%.1f, %.1f, %.1f) within %.0f s (last error %.1f mm).', ...
          targetXYZ(1), targetXYZ(2), targetXYZ(3), timeoutSec, err);
end
