function planes = build_planes(tform, cameraParams, cfg)
% BUILD_PLANES Builds every pixel <-> mm map used by the game from the single table
%   homography (tform) and the camera intrinsics.
%
%   planes.table   : the calibration plane (table surface).
%   planes.tableTop: top faces of dominoes lying on the table (assembly board, right half).
%   planes.bank    : struct array (levelMM, plane): top faces of dominoes resting on a
%                    support of height levelMM (piece bank, left half). The vision system
%                    picks, for every piece, the level whose plane gives the real domino size.
%
%   With cfg.useHeightCorrection = false every plane is the table plane (legacy behaviour).
    H0 = homography_matrix(tform);
    K  = intrinsic_matrix(cameraParams);

    if cfg.useHeightCorrection
        hTop = cfg.dominoHeightMM;
    else
        hTop = 0;
    end

    planes = struct();
    planes.table    = plane_at_height(H0, K, 0);
    planes.tableTop = plane_at_height(H0, K, hTop);

    levels = cfg.bank.levelsMM(:)';
    bank = struct('levelMM', cell(1, numel(levels)), 'plane', []);
    for i = 1:numel(levels)
        bank(i).levelMM = levels(i);
        if cfg.useHeightCorrection
            bank(i).plane = plane_at_height(H0, K, levels(i) + cfg.dominoHeightMM);
        else
            bank(i).plane = planes.table;
        end
    end
    planes.bank = bank;
end

function K = intrinsic_matrix(cameraParams)
    if isprop(cameraParams, 'Intrinsics')
        K = cameraParams.Intrinsics.K;
    else
        K = cameraParams.IntrinsicMatrix.';
    end
end
