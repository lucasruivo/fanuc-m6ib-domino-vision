function cfg = create_config(tableData)
% CREATE_CONFIG Builds the configuration struct of the Fanuc M-6iB Domino Game.
%   tableData is the content of calibration/table_homography.mat (optional: with
%   an empty struct every value falls back to its default).
%
%   Layout of the work cell (image split in X):
%     - LEFT half  : piece bank. Pieces may lie on the table or on black blocks of known
%                    heights (cfg.bank.levelsMM), so each piece has its own height z_i.
%     - RIGHT half : assembly board, directly on the table (chain along the robot Y axis).
    if nargin < 1 || isempty(tableData)
        tableData = struct();
    end
    gfd = @get_field_or_default;

    cfg = struct();
    cfg.projectName = 'Fanuc M-6iB Domino Game';

    %% Run mode and robot connection
    cfg.simulationMode = false;         % true: vision + planning without moving the robot
    cfg.robotIP        = '192.168.0.230';   % M-6iB controller (LR Mate 200iD: 192.168.0.231)
    cfg.robotPort      = 4900;
    cfg.gripperRobotId = 1;             % Gripper_Open/Close scheme: 1 = RO[1]/RO[2] pulses, 2 = DO[7]
                                        % (confirm in the lab which one drives the M-6iB jaws)

    %% Heights (robot world Z, mm)
    cfg.dominoHeightMM = 30.0;
    cfg.zDominoTop     = gfd(tableData, {'Z_domino_top', 'Z_topo_domino'}, 109.444);
    cfg.zTable         = cfg.zDominoTop - cfg.dominoHeightMM;

    % Bank levels (requirement A): heights of the black supports under the pieces, measured
    % from the table, in mm. 0 = table. Calibrated with calibration/calibrate_bank_levels.m.
    cfg.bank = struct();
    cfg.bank.levelsMM   = gfd(tableData, {'bankLevelsMM'}, 0);
    cfg.bank.calibrated = isfield(tableData, 'bankLevelsMM') && ~isempty(tableData.bankLevelsMM);
    cfg.bank.sizeBias   = gfd(tableData, {'bankSizeBias'}, 0);   % apparent linear size error (fraction)
    cfg.bank.ambiguityMargin = 0.03;    % |log area ratio| gap below which two levels are "tied"
    cfg.bank.minLevelForA    = 50.0;    % enunciado: planes >= 50 mm apart
    cfg.bank.levelsMM = sort(cfg.bank.levelsMM(:)');

    cfg.safeClearanceMM = 90.0;         % travel clearance above the highest domino top
    zSafeCalib      = gfd(tableData, {'Z_safe', 'Z_seguranca'}, 169.444);
    cfg.zSafe       = max(zSafeCalib, cfg.zDominoTop + max(cfg.bank.levelsMM) + cfg.safeClearanceMM);
    cfg.zPick       = gfd(tableData, {'Z_pick', 'Z_agarre'}, 94.444);   % gripping height on the table;
                                                                        % a piece at level L is gripped at zPick + L
    cfg.placeZOffsetMM = 1.5;           % release clearance above the table
    cfg.zPlace      = cfg.zPick + cfg.placeZOffsetMM;                   % board = table plane

    %% Gripper orientation
    cfg.wVertical = gfd(tableData, {'W_vertical'}, 179.222);
    cfg.pVertical = gfd(tableData, {'P_vertical'},  -0.396);
    cfg.rBase     = gfd(tableData, {'R_base'},     -88.973);
    cfg.gripperAngleOffsetDeg = 0.0;            % 90 if the jaws close along the 60 mm length

    %% Speeds, tolerances and timeouts
    cfg.jointSpeed      = 200;
    cfg.travelSpeed     = 250;
    cfg.approachSpeed   = 70;                   % purely vertical descent/ascent
    cfg.gripperPauseSec = 0.6;
    cfg.moveTimeoutSec  = 120.0;                % supports low pendant overrides (10-15%)
    cfg.arrivalTolMM    = 4.0;
    cfg.retractCartXYZ  = [400.0, 0.0, max(cfg.zSafe + 35.0, 245.0)];

    %% Assembly board (right half, on the table)
    cfg.initialPiece      = [5, 5];
    cfg.initialBoardPosMM = [776.395, 226.375];   % first piece [X, Y]
    cfg.boardAxisAngleDeg = 90.0;                 % 90 deg = chain along robot Y

    %% Domino geometry and vision thresholds
    cfg.dominoLengthMM  = 60.0;
    cfg.dominoWidthMM   = 30.0;
    cfg.dominoTolMM     = 12.0;
    cfg.minPipDiamMM    = 4.0;
    cfg.maxPipDiamMM    = 11.0;
    cfg.minPipCirc      = 0.55;
    cfg.minPipValue     = 1;
    cfg.maxPipValue     = 5;
    cfg.minBlobAreaPx   = 400;
    cfg.dockingGapMM    = 4.0;
    cfg.linkThresholdMM = 52.0;
    cfg.borderMarginPx  = 15;
    cfg.showVisionDebug = false;

    %% Calibration geometry
    cfg.useHeightCorrection   = true;   % height-aware pixel->mm maps (required for several bank levels)
    cfg.calibPointsMM         = gfd(tableData, {'ptsRobotAll'}, []);   % robot XY used to fit the homography
    cfg.calibCoverageMarginMM = 60.0;
    if ~cfg.useHeightCorrection
        cfg.bank.levelsMM = 0;          % without height-aware maps the levels cannot be told apart
    end

    %% Closed-loop verification and game flow
    cfg.verify = struct( ...
        'enabled',     true, ...
        'pickTolMM',   15.0, ...
        'placeTolMM',  12.0, ...
        'angleTolDeg', 15.0);
    cfg.maxAttempts          = 2;       % pick attempts per turn (retry when the piece was not taken)
    cfg.maxConsecutivePasses = 3;       % consecutive passes before the game is declared blocked
end
