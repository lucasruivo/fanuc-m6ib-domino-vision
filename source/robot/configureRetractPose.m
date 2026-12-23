function retract = configureRetractPose(robCOMM, jInit, posInit, tform, cameraParams, cfg)
% Computes a safe retract pose outside the camera view.
    j6Neutral = wrapAngle180(jInit(6));
    % Keep initial R orientation for retract
    rHome = cfg.rBase;
    if size(posInit, 1) >= 2
        rHome = posInit(2, 3);
    end
    retract = struct('useJoints', false, ...
                     'joints', jInit, ...
                     'j6Neutral', j6Neutral, ...
                     'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, rHome]);

    % Lift to Z_safe if starting low
    if posInit(1, 3) < cfg.zSafe - 2.0
        moveCartAbsSafe(robCOMM, posInit(1, 1), posInit(1, 2), cfg.zSafe, ...
                        posInit(2, 1), posInit(2, 2), posInit(2, 3), cfg.approachSpeed, cfg);
    end

    imgSize = cameraParams.ImageSize; % [height, width]
    calibH  = imgSize(1);
    calibW  = imgSize(2);

    posPx = transformPointsInverse(tform, posInit(1, 1:2));
    margin = 30;
    insideFOV = posPx(1) >= -margin && posPx(1) <= (calibW + margin) && ...
                posPx(2) >= -margin && posPx(2) <= (calibH + margin);

    if ~insideFOV && posInit(1, 3) >= cfg.zSafe - 2.0
        retract.useJoints = true;
        retract.joints = jInit;
        retract.joints(6) = j6Neutral;
        retract.cart = [posInit(1, 1), posInit(1, 2), max(posInit(1, 3), cfg.zSafe), ...
                        cfg.wVertical, cfg.pVertical, rHome];
    else
        st = strtrim(Check_Pos(robCOMM, retract.cart(1), retract.cart(2), retract.cart(3), ...
                               retract.cart(4), retract.cart(5), retract.cart(6)));
        if isempty(st) || contains(st, 'NOK', 'IgnoreCase', true)
            retract.cart(1) = posInit(1, 1);
            retract.cart(2) = posInit(1, 2);
            retract.cart(3) = max(posInit(1, 3), cfg.zSafe + 35.0);
        end
    end
end

