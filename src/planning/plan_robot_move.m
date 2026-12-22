function [movePlan, status] = plan_robot_move(scene, ctx)
% PLAN_ROBOT_MOVE Chooses the piece to play and the docking pose on the board.
%
%   scene : struct from perceive_scene (availablePieces, openEnds, endsInfo,
%           rightDominoes, imgSize, midX).
%   ctx   : struct with cfg, planes and robCOMM.
%
%   Pieces are picked at their own height (cfg.zPick + piece level) and always placed on
%   the table (cfg.zPlace), in line along the robot Y axis.
%
%   status (why the robot can or cannot move):
%     'ok'        a valid move was planned (movePlan filled)
%     'no-bank'   no available piece detected on the bank
%     'no-match'  no piece matches the open ends
%     'no-space'  matching pieces exist but the board has no room (image/overlap limits)
%     'no-reach'  matching pieces exist but the robot cannot reach pick or place poses
    cfg    = ctx.cfg;
    planes = ctx.planes;
    movePlan = [];
    status = 'ok';

    piecesTable = scene.availablePieces;
    if isempty(piecesTable) || height(piecesTable) == 0
        status = 'no-bank';
        return;
    end

    axisVec = [cosd(cfg.boardAxisAngleDeg), sind(cfg.boardAxisAngleDeg)];

    %% Case 1: empty board -> first piece goes to the fixed start pose
    if isempty(scene.openEnds)
        placeMM = cfg.initialBoardPosMM;
        anglePlace = atan2d(axisVec(2), axisVec(1));

        if ~inside_board_zone(placeMM, anglePlace, scene, ctx)
            status = 'no-space';
            return;
        end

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
            fprintf('[WARNING] Initial piece [%d|%d] not found on the bank; picking a random available piece.\n', v1, v2);
            pieceOrder = allRandom;
        end

        for idx = pieceOrder
            piece = piecesTable(idx, :);
            pickMM = [piece.X_mm, piece.Y_mm];
            zPick = cfg.zPick + piece.Level;
            [R_pick, R_place, useWpRBase] = compute_gripper_angles(piece.Angle, anglePlace, cfg);

            if check_pick_place_reach(ctx.robCOMM, pickMM(1), pickMM(2), zPick, R_pick, ...
                                      placeMM(1), placeMM(2), R_place, cfg)
                movePlan = build_move_plan(piece, [], pickMM, zPick, R_pick, placeMM, R_place, ...
                                           anglePlace, axisVec, useWpRBase, planes, cfg);
                return;
            end
        end
        status = 'no-reach';
        return;
    end

    %% Case 2: pieces on the board -> dock a compatible piece at one open end
    p1 = scene.openEnds(1);
    p2 = scene.openEnds(2);
    matches = (piecesTable.ValueA == p1) | (piecesTable.ValueB == p1) | ...
              (piecesTable.ValueA == p2) | (piecesTable.ValueB == p2);
    validIdx = find(matches);
    if isempty(validIdx)
        status = 'no-match';
        return;
    end

    pairs = zeros(0, 2);
    for k = 1:numel(validIdx)
        pIdx = validIdx(k);
        piece = piecesTable(pIdx, :);
        for e = 1:numel(scene.endsInfo)
            endVal = scene.endsInfo(e).value;
            if piece.ValueA == endVal || piece.ValueB == endVal
                pairs(end+1, :) = [pIdx, e]; %#ok<AGROW>
            end
        end
    end

    spaceFails = 0;
    reachFails = 0;
    for m = randperm(size(pairs, 1))
        pIdx = pairs(m, 1);
        eIdx = pairs(m, 2);
        piece = piecesTable(pIdx, :);
        endInfo = scene.endsInfo(eIdx);
        pickMM = [piece.X_mm, piece.Y_mm];
        zPick = cfg.zPick + piece.Level;

        % Straight-line docking along the board axis
        sgn = sign(dot(endInfo.out_dir_mm, axisVec));
        if sgn == 0
            sgn = 1;
        end
        placeDir = sgn * axisVec;

        dockHalfCenterMM = endInfo.half_center_mm + (cfg.dominoWidthMM + cfg.dockingGapMM) * placeDir;
        newCenterMM = dockHalfCenterMM + (cfg.dominoLengthMM / 4) * placeDir;

        % Orient the domino so the matching number faces the open end
        if piece.ValueA == endInfo.value && piece.ValueB ~= endInfo.value
            anglePlace = atan2d(placeDir(2), placeDir(1));
        elseif piece.ValueB == endInfo.value && piece.ValueA ~= endInfo.value
            anglePlace = atan2d(-placeDir(2), -placeDir(1));
        else
            anglePlace = atan2d(placeDir(2), placeDir(1));
        end

        if ~inside_board_zone(newCenterMM, anglePlace, scene, ctx) || ...
           has_overlap(newCenterMM, scene.rightDominoes, endInfo.domIdx, cfg)
            spaceFails = spaceFails + 1;
            continue;
        end

        [R_pick, R_place, useWpRBase] = compute_gripper_angles(piece.Angle, anglePlace, cfg);
        if ~check_pick_place_reach(ctx.robCOMM, pickMM(1), pickMM(2), zPick, R_pick, ...
                                   newCenterMM(1), newCenterMM(2), R_place, cfg)
            reachFails = reachFails + 1;
            continue;
        end

        movePlan = build_move_plan(piece, endInfo.value, pickMM, zPick, R_pick, newCenterMM, R_place, ...
                                   anglePlace, placeDir, useWpRBase, planes, cfg);
        return;
    end

    if reachFails > spaceFails
        status = 'no-reach';
    else
        status = 'no-space';
    end
end

function movePlan = build_move_plan(piece, targetEnd, pickMM, zPick, R_pick, placeMM, R_place, ...
                                    anglePlace, placeDir, useWpRBase, planes, cfg)
    axisVec = [cosd(anglePlace), sind(anglePlace)];
    c1MM = placeMM - 15 * axisVec;
    c2MM = placeMM + 15 * axisVec;
    targetPx = mm2px(planes.tableTop, placeMM);
    c1Px = mm2px(planes.tableTop, c1MM);
    c2Px = mm2px(planes.tableTop, c2MM);

    movePlan = struct( ...
        'piece', piece, ...
        'targetEnd', targetEnd, ...
        'X_pick', pickMM(1), ...
        'Y_pick', pickMM(2), ...
        'Z_pick', zPick, ...
        'levelMM', piece.Level, ...
        'R_pick', R_pick, ...
        'X_place', placeMM(1), ...
        'Y_place', placeMM(2), ...
        'R_place', R_place, ...
        'anglePlace', anglePlace, ...
        'placeDir', placeDir, ...
        'targetPx', targetPx, ...
        'useWaypointRBase', useWpRBase, ...
        'c1Px', c1Px, ...
        'c2Px', c2Px, ...
        'outsideCalibration', ~all(is_in_calibrated_area([pickMM; placeMM], ...
                                    cfg.calibPointsMM, cfg.calibCoverageMarginMM)));
end

function ok = inside_board_zone(centerMM, angleDeg, scene, ctx)
% All 4 corners of the target domino must stay inside the board half of the image
% (with a pixel margin).
    cfg = ctx.cfg;
    longAxis  = [cosd(angleDeg), sind(angleDeg)];
    shortAxis = [-longAxis(2), longAxis(1)];
    hl = cfg.dominoLengthMM / 2;
    hw = cfg.dominoWidthMM / 2;
    cornersMM = [
        centerMM + hl * longAxis + hw * shortAxis;
        centerMM + hl * longAxis - hw * shortAxis;
        centerMM - hl * longAxis + hw * shortAxis;
        centerMM - hl * longAxis - hw * shortAxis
    ];

    cornersPx = mm2px(ctx.planes.tableTop, cornersMM);
    m = cfg.borderMarginPx;
    imgH = scene.imgSize(1);
    imgW = scene.imgSize(2);
    ok = all(cornersPx(:, 1) >= (scene.midX + m)) && ...
         all(cornersPx(:, 1) <= (imgW - m)) && ...
         all(cornersPx(:, 2) >= m) && ...
         all(cornersPx(:, 2) <= (imgH - m));
end

function collides = has_overlap(newCenterMM, rightDominoes, endDomIdx, cfg)
% Ensures safe clearance between the new piece and the pieces already on the board.
    collides = false;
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
