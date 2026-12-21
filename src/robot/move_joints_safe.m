function move_joints_safe(robCOMM, j, cfg)
% MOVE_JOINTS_SAFE Flushes stale TCP bytes, sends Mov_Joints and waits for completion.
    flush_tcp_buffer(robCOMM);
    Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.jointSpeed, 1);
    ok = WaitForFanucToStop(robCOMM, cfg.moveTimeoutSec);
    if ~ok
        error('domino_game:JointMoveFailed', 'Joint move did not complete successfully.');
    end
end
