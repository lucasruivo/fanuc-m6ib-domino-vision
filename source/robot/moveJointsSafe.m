function moveJointsSafe(robCOMM, j, cfg)
% MOVEJOINTSSAFE Flushes stale TCP bytes, executes 10-arg Mov_Joints, and waits for completion.
    flushTCPBuffer(robCOMM);
    Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.jointSpeed, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:JointMoveFailed', ...
              'Joint move did not complete successfully.');
    end
end

