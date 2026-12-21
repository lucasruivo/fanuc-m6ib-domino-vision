function [scene, outcome] = take_robot_turn(scene, ctx)
% TAKE_ROBOT_TURN Plans, executes and verifies the robot move for the current scene.
%
%   Closed loop per attempt: plan -> Pick & Place -> new frame -> verify. If the piece
%   was not taken (failed grasp) the scene is re-planned, up to cfg.maxAttempts times.
%   Any robot error triggers a safe retract before the turn is aborted.
%
%   outcome: 'done' | 'simulated' | 'placed-mismatch' | 'pick-failed' | 'robot-error' |
%            'no-bank' | 'no-match' | 'no-space' | 'no-reach'
    cfg = ctx.cfg;
    st  = ctx.state;
    outcome = 'pick-failed';

    for attempt = 1:cfg.maxAttempts
        [movePlan, status] = plan_robot_move(scene, ctx);
        st.hFig = update_visualization(st.hFig, scene, movePlan, status, cfg);

        if ~strcmp(status, 'ok')
            print_status(status, scene);
            outcome = status;
            return;
        end

        print_move(movePlan, scene, cfg);

        if cfg.simulationMode
            fprintf('[SIMULATION MODE] Pick & Place simulated successfully.\n');
            outcome = 'simulated';
            return;
        end

        try
            execute_pick_and_place(ctx.robCOMM, movePlan, ctx.retract, cfg);
        catch ME
            fprintf(2, '[ROBOT ERROR] %s\n', ME.message);
            fprintf('[ROBOT] Attempting safe retract out of the workspace...\n');
            try
                safe_retract(ctx.robCOMM, ctx.retract, cfg);
            catch ME2
                fprintf(2, '[ROBOT ERROR] Safe retract failed: %s\n', ME2.message);
                rethrow(ME);
            end
            outcome = 'robot-error';
            return;
        end

        % Closed-loop verification (the robot is out of the camera field of view)
        scene = perceive_scene(ctx);
        v = verify_move(scene, movePlan, cfg);
        st.hFig = update_visualization(st.hFig, scene, [], 'ok', cfg);

        if v.pickOK && v.placeOK
            fprintf('[VERIFY] OK: piece placed (error %.1f mm, %.1f deg).\n', v.placeErrMM, v.placeErrDeg);
            outcome = 'done';
            return;
        elseif v.pickOK
            fprintf(['[VERIFY][WARNING] Piece left the bank but is not at the target ' ...
                     '(error %.1f mm, %.1f deg). Check the board before continuing.\n'], ...
                    v.placeErrMM, v.placeErrDeg);
            outcome = 'placed-mismatch';
            return;
        end

        fprintf('[VERIFY][WARNING] The piece is still on the bank (grasp failed). Attempt %d of %d.\n', ...
                attempt, cfg.maxAttempts);
        outcome = 'pick-failed';
    end
end

function print_move(movePlan, scene, cfg)
    fprintf('[ROBOT] Selected piece: [%d | %d] (ID %d)\n', ...
            movePlan.piece.ValueA, movePlan.piece.ValueB, movePlan.piece.ID);
    fprintf('        Pick  (bank, level +%.0f mm): (%.1f, %.1f) mm @ Z=%.1f | Ang=%.1f deg | R=%.1f deg\n', ...
            movePlan.levelMM, movePlan.X_pick, movePlan.Y_pick, movePlan.Z_pick, ...
            movePlan.piece.Angle, movePlan.R_pick);
    if isempty(scene.openEnds)
        fprintf('        Place (table): first piece at (%.1f, %.1f) mm @ Z=%.1f | Ang=%.1f deg | R=%.1f deg\n', ...
                movePlan.X_place, movePlan.Y_place, cfg.zPlace, movePlan.anglePlace, movePlan.R_place);
    else
        fprintf('        Place (table): docking at open end %d -> (%.1f, %.1f) mm @ Z=%.1f | Ang=%.1f deg | R=%.1f deg\n', ...
                movePlan.targetEnd, movePlan.X_place, movePlan.Y_place, cfg.zPlace, ...
                movePlan.anglePlace, movePlan.R_place);
    end
    if movePlan.levelMM >= cfg.bank.minLevelForA
        fprintf('        [REQ. A] The piece is lowered %.0f mm between pick and place planes.\n', movePlan.levelMM);
    end
    if movePlan.piece.LevelGap < cfg.bank.ambiguityMargin
        fprintf('        [WARNING] Height level of this piece is ambiguous: the higher level was assumed.\n');
    end
    if movePlan.outsideCalibration
        fprintf(['[WARNING] A pick/place point lies outside the calibrated area: ' ...
                 'positions are extrapolated. Add calibration points covering the workspace.\n']);
    end
end

function print_status(status, scene)
    switch status
        case 'no-bank'
            fprintf('[WARNING] No available pieces detected on the bank. Press [ENTER] to retry or "q" to quit.\n\n');
        case 'no-match'
            fprintf('[ROBOT] No compatible piece for [%d, %d]. Passing turn!\n\n', ...
                    scene.openEnds(1), scene.openEnds(2));
        case 'no-space'
            fprintf('[ROBOT] Matching piece(s) exist, but there is no free space on the board. Passing turn!\n\n');
        case 'no-reach'
            fprintf('[ROBOT] Matching piece(s) exist, but pick or place poses are out of the robot reach. Passing turn!\n\n');
    end
end
