function domino_game()
% DOMINO_GAME Fanuc M-6iB Domino Game: interactive domino game between a human player and
%   a Fanuc M-6iB robot, using computer vision and pneumatic Pick & Place.
%
%   Work cell (image split in X):
%     - LEFT half  : piece bank. Pieces lie on the table or on black blocks of known
%                    heights (>= 50 mm); vision estimates each piece's height.
%     - RIGHT half : assembly board, directly on the table.
%
%   Entry point only: the implementation lives in src/ (config, camera, geometry,
%   vision, planning, robot, game, ui). Calibration scripts are in calibration/.
    clc;
    close all;

    repoDir = fileparts(mfilename('fullpath'));
    addpath(genpath(fullfile(repoDir, 'src')));
    addpath(fullfile(repoDir, 'fanuctoolbox'));

    %% 1. Calibration, configuration and camera
    [cameraParams, tform, tableData] = load_calibrations(repoDir);
    cfg    = create_config(tableData);
    planes = build_planes(tform, cameraParams, cfg);
    check_setup(cfg);
    if ~cfg.simulationMode && numel(cfg.bank.levelsMM) > 1 && ~cfg.bank.calibrated
        error('domino_game:BankNotCalibrated', ...
              ['Bank levels are not calibrated: the gripper would descend to a guessed height. ' ...
               'Run calibration/calibrate_bank_levels.m (or use cfg.simulationMode = true).']);
    end

    cam = camera_open(cameraParams.ImageSize);
    camCleanup = onCleanup(@() camera_close(cam));

    ctx = struct('cfg', cfg, 'planes', planes, 'cameraParams', cameraParams, ...
                 'cam', cam, 'robCOMM', [], 'retract', [], 'state', GameState());

    %% 2. Robot connection and mandatory initial joint move
    if ~cfg.simulationMode
        [ctx.robCOMM, ctx.retract, robCleanup] = robot_connect(cfg, planes, cameraParams); %#ok<ASGLU>
    end

    %% 3. Turn loop
    fprintf('\n======================================================\n');
    fprintf('              FANUC M-6iB DOMINO GAME                 \n');
    fprintf('  Left Half:  piece bank (variable height)            \n');
    fprintf('  Right Half: assembly board (table)                  \n');
    fprintf('======================================================\n\n');

    st = ctx.state;
    while true
        commandwindow;
        cmd = input('Make your move and press [ENTER] for the robot turn (or "q" to quit): ', 's');
        if strcmpi(strtrim(cmd), 'q')
            fprintf('Game ended by user.\n');
            break;
        end

        st.turn = st.turn + 1;
        scene = perceive_scene(ctx);
        print_scene(scene);

        [~, outcome] = take_robot_turn(scene, ctx);
        if track_game_flow(st, outcome, cfg)
            break;
        end
        fprintf('------------------------------------------------------\n\n');
    end
end

function finished = track_game_flow(st, outcome, cfg)
% Counts passes and announces the end of the game or a blocked situation.
    finished = false;
    passes = {'no-bank', 'no-match', 'no-space', 'no-reach'};
    if any(strcmp(outcome, passes))
        st.consecutivePasses = st.consecutivePasses + 1;
    else
        st.consecutivePasses = 0;
    end

    if strcmp(outcome, 'no-bank') && st.turn > 1
        fprintf('[GAME OVER] The robot has no pieces left on the bank.\n');
        finished = true;
    elseif st.consecutivePasses >= cfg.maxConsecutivePasses
        fprintf(['[GAME BLOCKED] The robot passed %d turns in a row (last reason: %s). ' ...
                 'Fix the cause or type "q" to quit.\n'], st.consecutivePasses, outcome);
    end
end
