function [movePlan, hasValidMove, hasMatchingValue] = selectAndPlanMove( ...
    piecesTable, openEnds, endsInfo, rightDominoes, imgSize, midX, tform, robCOMM, cfg)
% SELECTANDPLANMOVE Plans the robot move strictly in a horizontal line along the robot Y axis:
%   - Empty board []: picks [5|5] (or random fallback) and places at [776.395, 226.375] at 90 deg.
%   - Non-empty board: filters pieces matching openEnds, chooses randomly among valid
%     candidates, and docks in-line along +Y or -Y with matching values adjacent.

    movePlan = [];
    hasValidMove = false;
    hasMatchingValue = false;

    %% Case 1: Empty board -> pick [5|5] and place at initial pose along Y
    if isempty(openEnds)
        hasMatchingValue = true;
        v1 = cfg.initialPiece(1);
        v2 = cfg.initialPiece(2);

        initIdx = find((piecesTable.ValueA == v1 & piecesTable.ValueB == v2) | ...
                       (piecesTable.ValueA == v2 & piecesTable.ValueB == v1));

        allRandom = randperm(height(piecesTable));
        if ~isempty(initIdx)
            initIdx = initIdx(randperm(numel(initIdx)));
            remaining = setdiff(allRandom, initIdx, 'stable');
            pieceOrder = [initIdx(:)', remaining(:)'];
        else
            fprintf('[WARNING] Initial piece [%d|%d] not found on the left half; picking a random available piece.\n', v1, v2);
            pieceOrder = allRandom;
        end

        X_place = cfg.initialBoardPosMM(1);
        Y_place = cfg.initialBoardPosMM(2);
        anglePlace = cfg.boardAxisAngleDeg; % 90 deg = along robot Y axis
        targetPx = transformPointsInverse(tform, [X_place, Y_place]);

        for idx = pieceOrder
            piece = piecesTable(idx, :);
            [X_pick, Y_pick] = pixelToTable(piece.X_px, piece.Y_px, tform);
            [R_pick, R_place, useWpRBase] = computeGripperAngles(piece.Angle, anglePlace, cfg);

            if checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
                movePlan = buildMovePlanStruct(piece, [], X_pick, Y_pick, R_pick, ...
                                               X_place, Y_place, R_place, anglePlace, ...
                                               [0, 1], targetPx, useWpRBase, tform);
                hasValidMove = true;
                return;
            end
        end
        return;
    end

    %% Case 2: Board has pieces -> filter compatible pieces and dock strictly along Y
    p1 = openEnds(1);
    p2 = openEnds(2);

    matchesP1 = (piecesTable.ValueA == p1) | (piecesTable.ValueB == p1);
    matchesP2 = (piecesTable.ValueA == p2) | (piecesTable.ValueB == p2);
    validIdx = find(matchesP1 | matchesP2);

    if isempty(validIdx)
        return;
    end
    hasMatchingValue = true;

    pairs = [];
    for k = 1:numel(validIdx)
        pIdx = validIdx(k);
        piece = piecesTable(pIdx, :);
        for e = 1:numel(endsInfo)
            endVal = endsInfo(e).value;
            if piece.ValueA == endVal || piece.ValueB == endVal
                pairs(end+1, :) = [pIdx, e]; %#ok<AGROW>
            end
        end
    end

    if isempty(pairs)
        return;
    end

    pairOrder = randperm(size(pairs, 1));

    for m = pairOrder
        pIdx = pairs(m, 1);
        eIdx = pairs(m, 2);
        piece = piecesTable(pIdx, :);
        endInfo = endsInfo(eIdx);

        [X_pick, Y_pick] = pixelToTable(piece.X_px, piece.Y_px, tform);

        % Strictly horizontal straight-line docking along robot Y (+Y or -Y)
        signY = 1.0;
        if endInfo.out_dir_mm(2) < 0
            signY = -1.0;
        end
        placeDir = [0.0, signY];

        dockHalfCenterMM = endInfo.half_center_mm + ...
                           (cfg.dominoWidthMM + cfg.dockingGapMM) * placeDir;
        newCenterMM = dockHalfCenterMM + (cfg.dominoLengthMM / 4) * placeDir;

        % Orient domino to +90 or -90 deg so the matching number faces the open end
        if piece.ValueA == endInfo.value && piece.ValueB ~= endInfo.value
            anglePlace = atan2d(placeDir(2), placeDir(1));
        elseif piece.ValueB == endInfo.value && piece.ValueA ~= endInfo.value
            anglePlace = atan2d(-placeDir(2), -placeDir(1));
        else
            % Matching double: also placed horizontally in-line
            anglePlace = atan2d(placeDir(2), placeDir(1));
        end

        if ~isInsideRightZone(newCenterMM, anglePlace, imgSize, midX, tform, cfg)
            continue;
        end
        if hasOverlap(newCenterMM, rightDominoes, endInfo.domIdx, cfg)
            continue;
        end

        [R_pick, R_place, useWpRBase] = computeGripperAngles(piece.Angle, anglePlace, cfg);

        if ~checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, ...
                                newCenterMM(1), newCenterMM(2), R_place, cfg)
            continue;
        end

        targetPx = transformPointsInverse(tform, newCenterMM);
        movePlan = buildMovePlanStruct(piece, endInfo.value, X_pick, Y_pick, R_pick, ...
                                       newCenterMM(1), newCenterMM(2), R_place, ...
                                       anglePlace, placeDir, targetPx, useWpRBase, tform);
        hasValidMove = true;
        return;
    end
end

function movePlan = buildMovePlanStruct(piece, targetEnd, X_pick, Y_pick, R_pick, ...
                                        X_place, Y_place, R_place, anglePlace, placeDir, targetPx, useWpRBase, tform)
    axisVec = [cosd(anglePlace), sind(anglePlace)];
    c1MM = [X_place, Y_place] - 15 * axisVec;
    c2MM = [X_place, Y_place] + 15 * axisVec;
    c1Px = transformPointsInverse(tform, c1MM);
    c2Px = transformPointsInverse(tform, c2MM);

    movePlan = struct( ...
        'piece', piece, ...
        'targetEnd', targetEnd, ...
        'X_pick', X_pick, ...
        'Y_pick', Y_pick, ...
        'R_pick', R_pick, ...
        'X_place', X_place, ...
        'Y_place', Y_place, ...
        'R_place', R_place, ...
        'anglePlace', anglePlace, ...
        'placeDir', placeDir, ...
        'targetPx', targetPx, ...
        'useWaypointRBase', useWpRBase, ...
        'c1Px', c1Px, ...
        'c2Px', c2Px);
end

function ok = isInsideRightZone(centerMM, angleDeg, imgSize, midX, tform, cfg)
% Verifies that all 4 corners of the target domino stay inside the right half with margin.
    imgH = imgSize(1);
    imgW = imgSize(2);

    longAxis  = [cosd(angleDeg), sind(angleDeg)];
    shortAxis = [-longAxis(2), longAxis(1)];

    cornersMM = [
        centerMM + 30 * longAxis + 15 * shortAxis;
        centerMM + 30 * longAxis - 15 * shortAxis;
        centerMM - 30 * longAxis + 15 * shortAxis;
        centerMM - 30 * longAxis - 15 * shortAxis
    ];

    cornersPx = transformPointsInverse(tform, cornersMM);
    m = cfg.borderMarginPx;

    ok = all(cornersPx(:, 1) >= (midX + m)) && ...
         all(cornersPx(:, 1) <= (imgW - m)) && ...
         all(cornersPx(:, 2) >= m) && ...
         all(cornersPx(:, 2) <= (imgH - m));
end

function collides = hasOverlap(newCenterMM, rightDominoes, endDomIdx, cfg)
% Ensures safe clearance between the new piece and existing pieces on the board.
    collides = false;
    if isempty(rightDominoes)
        return;
    end

    for k = 1:numel(rightDominoes)
        d = rightDominoes(k);
        if norm(newCenterMM - d.center_mm) < (cfg.dominoLengthMM - 10.0)
            collides = true;
            return;
        end
        if k ~= endDomIdx
            if norm(newCenterMM - d.center1_mm) < 38.0 || ...
               norm(newCenterMM - d.center2_mm) < 38.0
                collides = true;
                return;
            end
        end
    end
end

function [R_pick, R_place, useWaypointRBase] = computeGripperAngles(pickWorldAngle, placeWorldAngle, cfg)
% Chooses between 0-deg and 180-deg symmetric grip orientations to minimize cumulative
% J6 wrist twist (d1 + d2) during MOVL so pneumatic hoses never over-twist.
    R1_a = wrapAngle180(cfg.rBase + pickWorldAngle  + cfg.gripperAngleOffsetDeg);
    R2_a = wrapAngle180(cfg.rBase + placeWorldAngle + cfg.gripperAngleOffsetDeg);

    R1_b = wrapAngle180(R1_a + 180.0);
    R2_b = wrapAngle180(R2_a + 180.0);

    d1_a = wrapAngle180(R1_a - cfg.rBase);
    d2_a = wrapAngle180(R2_a - R1_a);
    costA = max(abs(d1_a), abs(d1_a + d2_a));

    d1_b = wrapAngle180(R1_b - cfg.rBase);
    d2_b = wrapAngle180(R2_b - R1_b);
    costB = max(abs(d1_b), abs(d1_b + d2_b));

    if costA <= costB
        R_pick  = R1_a;
        R_place = R2_a;
        cumTwist = abs(d1_a + d2_a);
    else
        R_pick  = R1_b;
        R_place = R2_b;
        cumTwist = abs(d1_b + d2_b);
    end

    % Insert mid-flight R_base reset at Z_safe if direct MOVL would twist > 170 deg
    useWaypointRBase = (cumTwist > 170.0);
end

function ok = checkPickPlaceReach(robCOMM, X_pick, Y_pick, R_pick, X_place, Y_place, R_place, cfg)
% Queries the Fanuc controller via Check_Pos to verify reachability of pick & place poses.
    if cfg.simulationMode || isempty(robCOMM)
        ok = true;
        return;
    end

    stPickSafe  = strtrim(Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zSafe,  cfg.wVertical, cfg.pVertical, R_pick));
    stPick      = strtrim(Check_Pos(robCOMM, X_pick,  Y_pick,  cfg.zPick,  cfg.wVertical, cfg.pVertical, R_pick));
    stPlaceSafe = strtrim(Check_Pos(robCOMM, X_place, Y_place, cfg.zSafe,  cfg.wVertical, cfg.pVertical, R_place));
    stPlace     = strtrim(Check_Pos(robCOMM, X_place, Y_place, cfg.zPlace, cfg.wVertical, cfg.pVertical, R_place));

    ok = ~isempty(stPickSafe)  && ~contains(stPickSafe,  'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPick)      && ~contains(stPick,      'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPlaceSafe) && ~contains(stPlaceSafe, 'NOK', 'IgnoreCase', true) && ...
         ~isempty(stPlace)     && ~contains(stPlace,     'NOK', 'IgnoreCase', true);
end

