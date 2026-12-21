function moveJointsSafe(robCOMM, j, cfg)
% MOVEJOINTSSAFE Flushes stale TCP bytes, executes 10-arg Mov_Joints, waits for controller
% acknowledgment, and blocks until Get_Joints confirms all 6 joints physically reached j
% and stopped moving (handles asynchronous RobCOMM replies such as 'Moving...1').
    flushTCPBuffer(robCOMM);
    Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.jointSpeed, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:JointMoveFailed', ...
              'Joint move was rejected or timed out.');
    end
    confirmJointsArrival(robCOMM, j, cfg);
end

function confirmJointsArrival(robCOMM, targetJ, cfg)
% Polls Get_Joints up to cfg.moveTimeoutSec until all 6 joints reach targetJ and settle.
    t0 = tic;
    lastLog = -2.0;
    prevJ = [];
    settledCount = 0;

    while toc(t0) < cfg.moveTimeoutSec
        jActual = Get_Joints(robCOMM);
        if ~isempty(jActual) && numel(jActual) == 6
            errMax = max(abs(jActual - targetJ));
            if ~isempty(prevJ)
                deltaMax = max(abs(jActual - prevJ));
            else
                deltaMax = inf;
            end

            if errMax <= cfg.jointTolDeg && deltaMax < 0.3
                settledCount = settledCount + 1;
                if settledCount >= 2
                    return;
                end
            else
                settledCount = 0;
            end

            elapsed = toc(t0);
            if elapsed - lastLog >= 2.0
                fprintf('        [ROBOT] Moving joints... max err: %.1f deg (J6: %.1f -> %.1f deg)\n', ...
                        errMax, jActual(6), targetJ(6));
                lastLog = elapsed;
            end

            prevJ = jActual;
        end
        pause(0.15);
    end

    error('domino_game:JointArrivalTimeout', ...
          'Timeout (%.0f s) waiting for joints to reach target (J6 target = %.1f deg).', ...
          cfg.moveTimeoutSec, targetJ(6));
end
