function cfg = createConfig(tableData)
% CREATECONFIG Builds the configuration struct from calibrated table heights and vision settings.
    cfg = struct();

    % Fanuc controller connection
    cfg.simulationMode = false;         % Set true to test vision & planning without moving the robot
    cfg.robotIP        = '192.168.0.230';
    cfg.robotPort      = 4900;

    % Gripper heights & orientation (supports both English and legacy .mat field names)
    cfg.zDominoTop     = getFieldOrDefault(tableData, {'Z_domino_top', 'Z_topo_domino'}, 109.444);
    zSafeCalib         = getFieldOrDefault(tableData, {'Z_safe', 'Z_seguranca'},         169.444);
    cfg.zSafe          = max(zSafeCalib, cfg.zDominoTop + 90.0); % High horizontal travel (~200 mm)
    cfg.zPick          = getFieldOrDefault(tableData, {'Z_pick', 'Z_agarre'},             94.444);
    cfg.placeZOffsetMM = 1.5;           % Slight release clearance above table
    cfg.zPlace         = cfg.zPick + cfg.placeZOffsetMM;
    cfg.wVertical      = getFieldOrDefault(tableData, {'W_vertical'},                    179.222);
    cfg.pVertical      = getFieldOrDefault(tableData, {'P_vertical'},                     -0.396);
    cfg.rBase          = getFieldOrDefault(tableData, {'R_base'},                        -88.973);

    % Optional 90-deg offset if physical jaws close along domino length (60 mm) instead of width (30 mm)
    cfg.gripperAngleOffsetDeg = 0.0;

    % Speeds, tolerances & timeouts (fanuctoolbox)
    cfg.jointSpeed         = 200;
    cfg.travelSpeed        = 250;
    cfg.approachSpeed      = 70;        % Controlled purely vertical descent/ascent
    cfg.gripperPauseSec    = 0.6;
    cfg.moveTimeoutSec     = 120.0;     % Supports low Teach Pendant overrides (e.g. 10-15%)
    cfg.arrivalTolMM       = 4.0;       % Cartesian XYZ arrival tolerance via Get_Cart_Abs
    cfg.grabArrivalTolMM   = 1.5;       % Stricter XYZ tolerance before closing/opening the gripper
    cfg.arrivalAngleTolDeg = 3.0;       % Orientation R arrival tolerance (deg)
    cfg.jointTolDeg        = 1.5;       % Joint-space arrival tolerance via Get_Joints (deg)
    cfg.retractCartXYZ     = [400.0, 0.0, max(cfg.zSafe + 35.0, 245.0)];

    % Initial piece & start pose (horizontal in image = aligned with robot Y axis)
    cfg.initialPiece      = [4, 2];
    cfg.initialBoardPosMM = [710.0, 226.375]; % [X, Y] in mm (Z uses calibrated cfg.zPlace)
    cfg.boardAxisAngleDeg = 90.0;             % 90 deg = along robot Y axis

    % Domino geometry & vision thresholds
    cfg.dominoLengthMM  = 60.0;
    cfg.dominoWidthMM   = 30.0;
    cfg.dominoTolMM     = 12.0;
    cfg.minPipDiamMM    = 4.0;
    cfg.maxPipDiamMM    = 11.0;
    cfg.minPipCirc      = 0.55;
    cfg.minPipValue     = 1;
    cfg.maxPipValue     = 5;
    cfg.minBlobAreaPx   = 400;
    cfg.dockingGapMM    = 12.0;         % Physical/visual gap between docked pieces (absorbs placement errors)
    cfg.linkThresholdMM = 52.0;         % Max distance between connected half-domino centers
    cfg.splitFraction   = 0.44;         % Dividing line as fraction of image width (lower = larger board side)
    cfg.borderMarginPx  = 15;           % Pixel safety margin inside right half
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
