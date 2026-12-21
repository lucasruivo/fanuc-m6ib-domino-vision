function v = verify_move(after, movePlan, cfg)
% VERIFY_MOVE Closed-loop check of a Pick & Place from a new frame taken after the robot
%   retracted out of the camera field of view.
%     pickOK  : the piece is no longer on the bank at the pick position.
%     placeOK : a piece with the same pips lies at the planned pose (position and angle).
    v = struct('pickOK', true, 'placeOK', true, 'placeErrMM', NaN, 'placeErrDeg', NaN);
    if ~cfg.verify.enabled
        return;
    end

    piece = movePlan.piece;
    vals = sort([piece.ValueA, piece.ValueB]);
    isDouble = (piece.ValueA == piece.ValueB);

    % Pick: is the piece still where it was picked?
    pickXY = [movePlan.X_pick, movePlan.Y_pick];
    for k = 1:numel(after.leftDominoes)
        d = after.leftDominoes(k);
        if isequal(sort([d.num1, d.num2]), vals) && norm(d.center_mm - pickXY) <= cfg.verify.pickTolMM
            v.pickOK = false;
            break;
        end
    end

    % Place: nearest matching piece on the board to the planned pose
    placeXY = [movePlan.X_place, movePlan.Y_place];
    bestErr = inf;
    bestDeg = inf;
    for k = 1:numel(after.rightDominoes)
        d = after.rightDominoes(k);
        if ~isequal(sort([d.num1, d.num2]), vals)
            continue;
        end
        err = norm(d.center_mm - placeXY);
        if isDouble
            degErr = abs(wrap_angle_180(d.angle_mm - movePlan.anglePlace));
            degErr = min(degErr, 180 - degErr);
        else
            expected = movePlan.anglePlace;
            if d.num1 ~= piece.ValueA
                expected = expected + 180;
            end
            degErr = abs(wrap_angle_180(d.angle_mm - expected));
        end
        if err < bestErr
            bestErr = err;
            bestDeg = degErr;
        end
    end

    v.placeErrMM  = bestErr;
    v.placeErrDeg = bestDeg;
    v.placeOK = isfinite(bestErr) && bestErr <= cfg.verify.placeTolMM && bestDeg <= cfg.verify.angleTolDeg;
end
