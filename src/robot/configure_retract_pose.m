function retract = configure_retract_pose(robCOMM, jInit, posInit, planes, cameraParams, cfg)
% CONFIGURE_RETRACT_POSE Sets up a high-Z retract pose outside the camera field of view
%   and stores the untwisted J6 angle.
    j6Neutral = wrap_angle_180(jInit(6));
    retract = struct('useJoints', false, ...
                     'joints', jInit, ...
                     'j6Neutral', j6Neutral, ...
                     'cart', [cfg.retractCartXYZ, cfg.wVertical, cfg.pVertical, cfg.rBase]);

    % Lift purely vertically first if starting below Z_safe
    if posInit(1, 3) < cfg.zSafe - 2.0
        move_cart_abs_safe(robCOMM, posInit(1, 1), posInit(1, 2), cfg.zSafe, ...
                           posInit(2, 1), posInit(2, 2), posInit(2, 3), cfg.approachSpeed, cfg);
    end

    imgSize = cameraParams.ImageSize;     % [height, width]
    posPx = mm2px(planes.table, posInit(1, 1:2));
    margin = 30;
    insideFOV = posPx(1) >= -margin && posPx(1) <= (imgSize(2) + margin) && ...
                posPx(2) >= -margin && posPx(2) <= (imgSize(1) + margin);

    if ~insideFOV && posInit(1, 3) >= cfg.zSafe - 2.0
        retract.useJoints = true;
        retract.joints = jInit;
        retract.joints(6) = j6Neutral;
        retract.cart = [posInit(1, 1), posInit(1, 2), max(posInit(1, 3), cfg.zSafe), ...
                        cfg.wVertical, cfg.pVertical, cfg.rBase];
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
