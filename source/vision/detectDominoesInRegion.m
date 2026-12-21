function dominoes = detectDominoesInRegion(imgRegion, offsetX, tform, cfg)
% DETECTDOMINOESINREGION Detects 60x30 mm dominoes on a matte black background,
% applying offsetX before converting pixel coordinates to robot world mm via tform.
    dominoes = struct('id', {}, 'num1', {}, 'num2', {}, ...
                      'center_mm', {}, 'center1_mm', {}, 'center2_mm', {}, ...
                      'angle_mm', {}, 'center_px', {}, 'center1_px', {}, 'center2_px', {});

    if isempty(imgRegion)
        return;
    end

    gray = rgb2gray(imgRegion);

    % Global Otsu threshold separates white domino tops from the black matte table
    bwWhite = imbinarize(gray);
    bwWhite = imopen(bwWhite, strel('disk', 1));

    % Fill black pip holes to obtain solid domino silhouettes
    bwSolid = imfill(bwWhite, 'holes');
    bwSolid = bwareaopen(bwSolid, cfg.minBlobAreaPx);

    % Split touching domino blobs if any exist
    bwSolid = splitTouchingBlobs(bwSolid, offsetX, tform, cfg);

    [L, numCandidates] = bwlabel(bwSolid);
    domStats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');

    rectFactor = sqrt(3) / 2;
    validCount = 0;

    for k = 1:numCandidates
        cLocal = domStats(k).Centroid;
        cFull  = cLocal + [offsetX, 0];
        ori    = domStats(k).Orientation;
        a      = (domStats(k).MajorAxisLength / 2) * rectFactor;
        b      = (domStats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        % Real-world length & width (mm) via global homography
        [pL1_x, pL1_y] = pixelToTable(cFull(1) - a * longAxis(1),  cFull(2) - a * longAxis(2),  tform);
        [pL2_x, pL2_y] = pixelToTable(cFull(1) + a * longAxis(1),  cFull(2) + a * longAxis(2),  tform);
        lengthMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelToTable(cFull(1) - b * shortAxis(1), cFull(2) - b * shortAxis(2), tform);
        [pC2_x, pC2_y] = pixelToTable(cFull(1) + b * shortAxis(1), cFull(2) + b * shortAxis(2), tform);
        widthMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if abs(lengthMM - cfg.dominoLengthMM) > cfg.dominoTolMM || ...
           abs(widthMM  - cfg.dominoWidthMM)  > cfg.dominoTolMM
            if cfg.showVisionDebug
                fprintf('[Vision] Candidate %d rejected (%.1f x %.1f mm)\n', k, lengthMM, widthMM);
            end
            continue;
        end

        % Isolate black pips inside this domino
        domMask = (L == k);
        domPips = domMask & ~bwWhite;
        domPips = imclose(domPips, strel('disk', 1));
        domPips = imfill(domPips, 'holes');

        pipStats = regionprops(domPips, 'Centroid', 'EquivDiameter', 'Circularity');
        if isempty(pipStats)
            continue;
        end

        pipPtsPx = [];
        for p = 1:numel(pipStats)
            cpFull = pipStats(p).Centroid + [offsetX, 0];
            rp = pipStats(p).EquivDiameter / 2;

            [cp_x, cp_y]     = pixelToTable(cpFull(1), cpFull(2), tform);
            [edge_x, edge_y] = pixelToTable(cpFull(1) + rp, cpFull(2), tform);
            diamMM = 2 * hypot(edge_x - cp_x, edge_y - cp_y);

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

        [cx_mm, cy_mm]   = pixelToTable(cFull(1), cFull(2), tform);
        [c1x_mm, c1y_mm] = pixelToTable(c1_px(1), c1_px(2), tform);
        [c2x_mm, c2y_mm] = pixelToTable(c2_px(1), c2_px(2), tform);

        angle_mm = atan2d(c2y_mm - c1y_mm, c2x_mm - c1x_mm);

        validCount = validCount + 1;
        dominoes(validCount).id         = validCount;
        dominoes(validCount).num1       = num1;
        dominoes(validCount).num2       = num2;
        dominoes(validCount).center_mm  = [cx_mm, cy_mm];
        dominoes(validCount).center1_mm = [c1x_mm, c1y_mm];
        dominoes(validCount).center2_mm = [c2x_mm, c2y_mm];
        dominoes(validCount).angle_mm   = angle_mm;
        dominoes(validCount).center_px  = cFull;
        dominoes(validCount).center1_px = c1_px;
        dominoes(validCount).center2_px = c2_px;
    end
end

function bwSplit = splitTouchingBlobs(bwSolid, offsetX, tform, cfg)
% Attempts to split oversized connected blobs (e.g., two dominoes pushed flush together).
    bwSplit = bwSolid;
    [L, n] = bwlabel(bwSolid);
    if n == 0
        return;
    end

    stats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');
    rectFactor = sqrt(3) / 2;

    for k = 1:n
        cFull = stats(k).Centroid + [offsetX, 0];
        ori   = stats(k).Orientation;
        a     = (stats(k).MajorAxisLength / 2) * rectFactor;
        b     = (stats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        [pL1_x, pL1_y] = pixelToTable(cFull(1) - a * longAxis(1),  cFull(2) - a * longAxis(2),  tform);
        [pL2_x, pL2_y] = pixelToTable(cFull(1) + a * longAxis(1),  cFull(2) + a * longAxis(2),  tform);
        lengthMM = hypot(pL2_x - pL1_x, pL2_y - pL1_y);

        [pC1_x, pC1_y] = pixelToTable(cFull(1) - b * shortAxis(1), cFull(2) - b * shortAxis(2), tform);
        [pC2_x, pC2_y] = pixelToTable(cFull(1) + b * shortAxis(1), cFull(2) + b * shortAxis(2), tform);
        widthMM = hypot(pC2_x - pC1_x, pC2_y - pC1_y);

        if lengthMM <= cfg.dominoLengthMM + cfg.dominoTolMM && ...
           widthMM  <= cfg.dominoWidthMM  + cfg.dominoTolMM
            continue;
        end

        blobMask = (L == k);
        didSplit = false;

        for r = [3, 5]
            cand = imopen(blobMask, strel('disk', r));
            cand = bwareaopen(cand, cfg.minBlobAreaPx);
            [~, nSub] = bwlabel(cand);
            if nSub >= 2
                bwSplit(blobMask) = false;
                bwSplit = bwSplit | cand;
                didSplit = true;
                break;
            end
        end

        % Collinear pair pushed flush end-to-end (~120x30 mm): bisect along midpoint
        if ~didSplit && abs(lengthMM - 2 * cfg.dominoLengthMM) <= 2 * cfg.dominoTolMM && ...
           abs(widthMM - cfg.dominoWidthMM) <= cfg.dominoTolMM
            [ys, xs] = find(blobMask);
            cLocal = stats(k).Centroid;
            proj = (xs - cLocal(1)) * longAxis(1) + (ys - cLocal(2)) * longAxis(2);
            cut = abs(proj) <= 1.5;
            cutIdx = sub2ind(size(bwSplit), ys(cut), xs(cut));
            bwSplit(cutIdx) = false;
        end
    end
end

