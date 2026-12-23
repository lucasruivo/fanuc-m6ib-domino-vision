function cfg = createConfig(tableData)
% System and vision configuration parameters.
    cfg = struct();

    % Fanuc connection
    cfg.simulationMode = false;         % true = run without robot
    cfg.robotIP        = '192.168.0.230';
    cfg.robotPort      = 4900;

    % Gripper heights and orientation
    cfg.zDominoTop     = getFieldOrDefault(tableData, {'Z_domino_top', 'Z_topo_domino'}, 109.444);
    zSafeCalib         = getFieldOrDefault(tableData, {'Z_safe', 'Z_seguranca'},         169.444);
    cfg.zSafe          = max(zSafeCalib, cfg.zDominoTop + 90.0);
    cfg.zPick          = getFieldOrDefault(tableData, {'Z_pick', 'Z_agarre'},             94.444);
    cfg.placeZOffsetMM = 1.5;
    cfg.zPlace         = cfg.zPick + cfg.placeZOffsetMM;
    cfg.wVertical      = getFieldOrDefault(tableData, {'W_vertical'},                    179.222);
    cfg.pVertical      = getFieldOrDefault(tableData, {'P_vertical'},                     -0.396);
    cfg.rBase          = getFieldOrDefault(tableData, {'R_base'},                        -88.973);

    % Gripper jaw angle offset (deg)
    cfg.gripperAngleOffsetDeg = 0.0;

    % Motion speeds and tolerances
    cfg.jointSpeed         = 200;
    cfg.travelSpeed        = 250;
    cfg.approachSpeed      = 70;
    cfg.gripperPauseSec    = 0.6;
    cfg.moveTimeoutSec     = 120.0;
    cfg.arrivalTolMM       = 4.0;
    cfg.grabArrivalTolMM   = 1.5;
    cfg.arrivalAngleTolDeg = 3.0;
    cfg.jointTolDeg        = 1.5;
    cfg.retractCartXYZ     = [400.0, 0.0, max(cfg.zSafe + 35.0, 245.0)];

    % Initial piece and board pose
    cfg.initialPiece      = [4, 2];
    cfg.initialBoardPosMM = [710.0, 226.375]; % [X, Y] mm
    cfg.boardAxisAngleDeg = 90.0;             % along robot Y axis

    % Domino geometry and vision thresholds
    cfg.dominoLengthMM  = 60.0;
    cfg.dominoWidthMM   = 30.0;
    cfg.dominoTolMM     = 12.0;
    cfg.minPipDiamMM    = 4.0;
    cfg.maxPipDiamMM    = 11.0;
    cfg.minPipCirc      = 0.55;
    cfg.minPipValue     = 1;
    cfg.maxPipValue     = 5;
    cfg.minBlobAreaPx   = 400;
    cfg.dockingGapMM    = 12.0;         % gap between docked pieces (mm)
    cfg.linkThresholdMM = 52.0;         % max distance between linked halves (mm)
    cfg.splitFraction   = 0.44;         % bank/board image split ratio
    cfg.borderMarginPx  = 15;
    cfg.showVisionDebug = false;
end

function val = getFieldOrDefault(s, fieldNames, defaultVal)
    for k = 1:numel(fieldNames)
        name = fieldNames{k};
        if isfield(s, name) && ~isempty(s.(name))
            val = double(s.(name));
            return;
        end
    end
    val = defaultVal;
end
