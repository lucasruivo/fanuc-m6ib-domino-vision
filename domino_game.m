function domino_game()
% DOMINO_GAME Entry point for the interactive Fanuc M-6iB domino game (single-layer version).
%   Orchestrates calibration loading, vision detection, move planning, and Fanuc Pick & Place
%   using modular functions located in source/ and fanuctoolbox/.
%
%   Horizontal image split (X axis):
%     - Left half:  Available pieces (piece bank)
%     - Right half: Assembly board (horizontal chain along robot Y axis)

    clc;
    close all;

    repoDir = fileparts(mfilename('fullpath'));
    addpath(genpath(fullfile(repoDir, 'source')));
    addpath(fullfile(repoDir, 'fanuctoolbox'));

    %% 1. Load calibration files and configuration
    [cameraParams, tform, tableData] = loadCalibrations(repoDir);
    cfg = createConfig(tableData);

    %% 2. Connect to Fanuc and run mandatory initial joint move
    robCOMM = [];
    cleanupObj = []; %#ok<NASGU>
    retract = struct('useJoints', false, ...
                     'joints', zeros(1, 6), ...
                     'j6Neutral', cfg.rBase, ...
                     'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    if ~cfg.simulationMode
        fprintf('Connecting to Fanuc controller (%s:%d)...\n', cfg.robotIP, cfg.robotPort);
        robCOMM = Comm_Open(cfg.robotPort, cfg.robotIP);
        cleanupObj = onCleanup(@() safeCloseComm(robCOMM));

        jInit = Get_Joints(robCOMM);
        posInit = Get_Cart_Abs(robCOMM);
        if isempty(jInit) || numel(jInit) ~= 6 || isempty(posInit) || size(posInit, 1) < 2
            error('domino_game:RobotReadFailed', ...
                  'Failed to read initial joints or Cartesian pose from the Fanuc controller.');
        end

        % Neutral untwisted J6 within [-180, +180] deg to protect pneumatic air hoses
        j6Neutral = wrapAngle180(jInit(6));
        jStart = jInit;
        jStart(6) = j6Neutral;

        % Mandatory in RobCOMM: execute a Joint move first before Cartesian moves
        moveJointsSafe(robCOMM, jStart, cfg);

        % Lift vertically if needed and park outside the camera FOV with neutral J6
        retract = configureRetractPose(robCOMM, jStart, posInit, tform, cameraParams, cfg);
        retractOutOfView(robCOMM, retract, cfg);
    else
        fprintf('[SIMULATION MODE] Running without physical Fanuc connection.\n');
    end

    %% 3. Main turn loop
    fprintf('\n======================================================\n');
    fprintf('                FANUC DOMINO GAME                     \n');
    fprintf('  Left Half:  Available pieces (bank)                 \n');
    fprintf('  Right Half: Assembly board                          \n');
    fprintf('======================================================\n\n');

    hFig = [];
    gameStarted = false;   % true once a piece has been seen on / placed on the board

    while true
        commandwindow;
        cmd = input('Make your move and press [ENTER] for the robot turn (or "q" to quit): ', 's');
        if strcmpi(strtrim(cmd), 'q')
            fprintf('Game ended by user.\n');
            break;
        end

        % 3.1 Capture undistorted frame and split horizontally in X
        img = captureCalibratedImage(cameraParams, cfg);
        [imgH, imgW, ~] = size(img);
        midX = floor(cfg.splitFraction * imgW);   % dividing line (bank | board)

        imgLeft  = img(:, 1:midX, :);
        imgRight = img(:, midX+1:end, :);

        % 3.2 Computer vision on both halves
        [availablePieces, leftDominoes] = detectLeftPieces(imgLeft, 0, tform, cfg);
        [openEnds, endsInfo, rightDominoes] = detectRightOpenEnds(imgRight, midX, tform, cfg);

        fprintf('\n--- Detected Board State ---\n');
        if isempty(availablePieces)
            fprintf('Left Half: no valid pieces detected.\n');
        else
            fprintf('Left Half (%d available piece(s)):\n', height(availablePieces));
            disp(availablePieces);
        end

        if isempty(openEnds)
            fprintf('Right Half: empty board [].\n');
        else
            fprintf('Right Half (%d piece(s)): open ends = [%d, %d].\n', ...
                    numel(rightDominoes), openEnds(1), openEnds(2));
        end

        if isempty(availablePieces)
            hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                       openEnds, [], cfg);
            fprintf('[WARNING] No available pieces detected on the left half. Press [ENTER] to retry or "q" to quit.\n\n');
            continue;
        end

        % 3.2b Consistency guards: never (re)start the game by accident
        if ~isempty(openEnds)
            gameStarted = true;
        end
        if isempty(openEnds)
            if gameStarted
                fprintf(['[STOP] The board was in play but is now detected as empty []. ' ...
                         'Cannot continue safely (pieces not detected or removed). ' ...
                         'Check lighting/camera and restart the game.\n\n']);
                hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                           openEnds, [], cfg);
                break;
            end
            hasInitial = any((availablePieces.ValueA == cfg.initialPiece(1) & availablePieces.ValueB == cfg.initialPiece(2)) | ...
                             (availablePieces.ValueA == cfg.initialPiece(2) & availablePieces.ValueB == cfg.initialPiece(1)));
            if ~hasInitial
                fprintf(['[STOP] Empty board and the initial piece [%d|%d] is not on the bank. ' ...
                         'The robot cannot start the game. Put the piece on the left half and restart.\n\n'], ...
                        cfg.initialPiece(1), cfg.initialPiece(2));
                hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                           openEnds, [], cfg);
                break;
            end
        end

        % 3.3 Robot decision and placement planning
        [movePlan, hasValidMove, hasMatchingValue] = selectAndPlanMove( ...
            availablePieces, openEnds, endsInfo, rightDominoes, ...
            [imgH, imgW], midX, tform, robCOMM, cfg);

        hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, ...
                                   openEnds, movePlan, cfg);

        if ~hasValidMove
            if ~hasMatchingValue
                fprintf('[ROBOT] No compatible piece for [%d, %d]. Passing turn! Press [ENTER] to continue.\n\n', ...
                        openEnds(1), openEnds(2));
            else
                fprintf('[ROBOT] Matching piece(s) exist, but no valid space/reach on the board. Passing turn!\n\n');
            end
            continue;
        end

        fprintf('[ROBOT] Selected piece: [%d | %d] (ID %d)\n', ...
                movePlan.piece.ValueA, movePlan.piece.ValueB, movePlan.piece.ID);
        fprintf('        Pick  (Left):  Px=(%.1f, %.1f) -> Table=(%.1f, %.1f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                movePlan.piece.X_px, movePlan.piece.Y_px, movePlan.X_pick, movePlan.Y_pick, ...
                movePlan.piece.Angle, movePlan.R_pick);
        if isempty(openEnds)
            fprintf('        Place (Right): Initial piece [%d|%d] at start pose -> Table=(%.3f, %.3f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                    movePlan.piece.ValueA, movePlan.piece.ValueB, ...
                    movePlan.X_place, movePlan.Y_place, movePlan.anglePlace, movePlan.R_place);
        else
            fprintf('        Place (Right): Docking at open end %d -> Table=(%.1f, %.1f) mm | Ang=%.1f deg | R=%.1f deg\n', ...
                    movePlan.targetEnd, movePlan.X_place, movePlan.Y_place, movePlan.anglePlace, movePlan.R_place);
        end

        % 3.4 Execute Pick & Place with fanuctoolbox
        if ~cfg.simulationMode
            executePickAndPlaceFanuc(robCOMM, movePlan, retract, cfg);
            gameStarted = true;
        else
            fprintf('[SIMULATION MODE] Pick & Place simulated successfully.\n');
            gameStarted = true;
        end
        fprintf('------------------------------------------------------\n\n');
    end
end
