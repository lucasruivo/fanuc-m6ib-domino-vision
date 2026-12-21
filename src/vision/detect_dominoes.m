function dominoes = detect_dominoes(imgRegion, offsetX, candidates, cfg)
% DETECT_DOMINOES Detects 60x30 mm dominoes (white top, black pips) on a matte black
%   background and returns a struct array with pip values, centres, angle and HEIGHT LEVEL.
%
%   imgRegion  : RGB image region (undistorted).
%   offsetX    : x offset of the region inside the full frame (pixels).
%   candidates : struct array (levelMM, plane): pixel->mm maps of the domino TOP faces for
%                every support height a piece may have (see build_planes). A single plane
%                struct (field H) is accepted and means "level 0".
%
%   Height from apparent size (requirement A, z_i): a domino nearer the camera looks
%   bigger. For every blob the candidate whose plane gives sizes closest to 60 x 30 mm is
%   chosen. When two levels are nearly tied the HIGHER one is kept (a wrongly low level
%   would drive the gripper into the piece; a wrongly high one only misses the grasp and
%   is caught by the closed-loop verification).
%
%   Fields: id, num1, num2, center_mm, center1_mm, center2_mm, angle_mm (direction
%   num1 -> num2 in the robot world frame), center_px, center1_px, center2_px,
%   levelMM, levelGap (log-area gap to the 2nd best level), ambiguous, length_mm, width_mm.
    dominoes = struct('id', {}, 'num1', {}, 'num2', {}, ...
                      'center_mm', {}, 'center1_mm', {}, 'center2_mm', {}, ...
                      'angle_mm', {}, 'center_px', {}, 'center1_px', {}, 'center2_px', {}, ...
                      'levelMM', {}, 'levelGap', {}, 'ambiguous', {}, ...
                      'length_mm', {}, 'width_mm', {});

    if isempty(imgRegion)
        return;
    end
    if isfield(candidates, 'H')
        candidates = struct('levelMM', 0, 'plane', candidates);
    end
    nc = numel(candidates);
    scale = 1 + cfg.bank.sizeBias;

    gray = rgb2gray(imgRegion);

    % Global Otsu threshold separates the white tops from the matte black table
    bwWhite = imbinarize(gray);
    bwWhite = imopen(bwWhite, strel('disk', 1));

    % Fill the black pip holes to obtain solid silhouettes
    bwSolid = imfill(bwWhite, 'holes');
    bwSolid = bwareaopen(bwSolid, cfg.minBlobAreaPx);
    bwSolid = split_touching_blobs(bwSolid, offsetX, candidates, cfg);

    [L, numCandidates] = bwlabel(bwSolid);
    domStats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

    rectFactor = sqrt(3) / 2;
    validCount = 0;

    for k = 1:numCandidates
        cFull = domStats(k).Centroid + [offsetX, 0];
        ori   = domStats(k).Orientation;
        a     = (domStats(k).MajorAxisLength / 2) * rectFactor;
        b     = (domStats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        % Measured size under every candidate plane (corrected by the calibrated bias)
        sizes = zeros(nc, 2);
        for ci = 1:nc
            [sizes(ci, 1), sizes(ci, 2)] = blob_size_mm(cFull, a, b, longAxis, shortAxis, candidates(ci).plane);
        end
        corr = sizes / scale;
        areaErr = abs(log(corr(:, 1) .* corr(:, 2) / (cfg.dominoLengthMM * cfg.dominoWidthMM)));

        [bestErr, ci] = min(areaErr);
        gap = Inf;
        ambiguous = false;
        if nc > 1
            sortedErr = sort(areaErr);
            gap = sortedErr(2) - sortedErr(1);
            if gap < cfg.bank.ambiguityMargin
                ambiguous = true;
                tied = find(areaErr - bestErr < cfg.bank.ambiguityMargin);
                [~, j] = max([candidates(tied).levelMM]);
                ci = tied(j);
            end
        end
        plane = candidates(ci).plane;
        lengthMM = corr(ci, 1);
        widthMM  = corr(ci, 2);

        if abs(lengthMM - cfg.dominoLengthMM) > cfg.dominoTolMM || ...
           abs(widthMM  - cfg.dominoWidthMM)  > cfg.dominoTolMM
            if cfg.showVisionDebug
                fprintf('[Vision] Candidate %d rejected (%.1f x %.1f mm)\n', k, lengthMM, widthMM);
            end
            continue;
        end

        % Isolate the black pips inside this domino
        domMask = (L == k);
        domPips = domMask & ~bwWhite;
        domPips = imclose(domPips, strel('disk', 1));
        domPips = imfill(domPips, 'holes');

        pipStats = regionprops(domPips, 'Centroid', 'EquivDiameter', 'Circularity');
        if isempty(pipStats)
            continue;
        end

        pipPtsPx = zeros(0, 2);
        for p = 1:numel(pipStats)
            cpFull = pipStats(p).Centroid + [offsetX, 0];
            rp = pipStats(p).EquivDiameter / 2;

            pm = px2mm(plane, [cpFull; cpFull(1) + rp, cpFull(2)]);
            diamMM = 2 * hypot(pm(2, 1) - pm(1, 1), pm(2, 2) - pm(1, 2));

            if diamMM >= cfg.minPipDiamMM && diamMM <= cfg.maxPipDiamMM && ...
               pipStats(p).Circularity >= cfg.minPipCirc
                pipPtsPx(end+1, :) = cpFull; %#ok<AGROW>
            end
        end

        if size(pipPtsPx, 1) < 2
            continue;
        end

        proj = (pipPtsPx - cFull) * longAxis';
        num1 = sum(proj < 0);
        num2 = sum(proj >= 0);

        if num1 < cfg.minPipValue || num1 > cfg.maxPipValue || ...
           num2 < cfg.minPipValue || num2 > cfg.maxPipValue
            if cfg.showVisionDebug
                fprintf('[Vision] Candidate %d out-of-range reading [%d|%d]\n', k, num1, num2);
            end
            continue;
        end

        c1_px = cFull - (0.5 * a) * longAxis;
        c2_px = cFull + (0.5 * a) * longAxis;

        ptsMM = px2mm(plane, [cFull; c1_px; c2_px]);
        angle_mm = atan2d(ptsMM(3, 2) - ptsMM(2, 2), ptsMM(3, 1) - ptsMM(2, 1));

        validCount = validCount + 1;
        dominoes(validCount).id         = validCount;
        dominoes(validCount).num1       = num1;
        dominoes(validCount).num2       = num2;
        dominoes(validCount).center_mm  = ptsMM(1, :);
        dominoes(validCount).center1_mm = ptsMM(2, :);
        dominoes(validCount).center2_mm = ptsMM(3, :);
        dominoes(validCount).angle_mm   = angle_mm;
        dominoes(validCount).center_px  = cFull;
        dominoes(validCount).center1_px = c1_px;
        dominoes(validCount).center2_px = c2_px;
        dominoes(validCount).levelMM    = candidates(ci).levelMM;
        dominoes(validCount).levelGap   = gap;
        dominoes(validCount).ambiguous  = ambiguous;
        dominoes(validCount).length_mm  = sizes(ci, 1);
        dominoes(validCount).width_mm   = sizes(ci, 2);
    end
end
