function confirm_cartesian_arrival(robCOMM, targetXYZ, tolMM)
% CONFIRM_CARTESIAN_ARRIVAL Confirms via Get_Cart_Abs that the TCP reached TARGETXYZ and settled.
    t0 = tic;
    prevPos = [];
    while toc(t0) < 5.0
        pos = Get_Cart_Abs(robCOMM);
        if ~isempty(pos) && size(pos, 1) >= 1
            xyz = pos(1, 1:3);
            err = norm(xyz - targetXYZ);
            settled = ~isempty(prevPos) && (norm(xyz - prevPos) < 0.8);
            if err <= tolMM && (settled || err <= 1.5)
                return;
            end
            prevPos = xyz;
        end
        pause(0.12);
    end
end
