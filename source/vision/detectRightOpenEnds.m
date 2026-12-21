function [openEnds, endsInfo, rightDominoes] = detectRightOpenEnds(imgRight, offsetX, tform, cfg)
% DETECTRIGHTOPENENDS Analyzes the horizontal chain on the right half and returns:
%   - openEnds: [end1, end2] or [] if the board is empty
%   - endsInfo: 2-element struct array with value, half_center_mm, out_dir_mm, half_center_px
    rightDominoes = detectDominoesInRegion(imgRight, offsetX, tform, cfg);
    n = numel(rightDominoes);

    if n == 0
        openEnds = [];
        endsInfo = struct([]);
        return;
    end

    if n == 1
        d = rightDominoes(1);
        u12 = normalizeVec(d.center2_mm - d.center1_mm);
        endsInfo = [ ...
            makeEndStruct(1, d.num1, d.center1_mm, -u12, d.center1_px), ...
            makeEndStruct(1, d.num2, d.center2_mm,  u12, d.center2_px) ...
        ];
        openEnds = [d.num1, d.num2];
        return;
    end

    % Build candidate links between half-dominoes of distinct pieces
    edges = struct('i', {}, 'j', {}, 'a', {}, 'b', {}, 'dist', {});
    for i = 1:(n - 1)
        ci = {rightDominoes(i).center1_mm, rightDominoes(i).center2_mm};
        for j = (i + 1):n
            cj = {rightDominoes(j).center1_mm, rightDominoes(j).center2_mm};
            bestDist = inf;
            bestA = 1;
            bestB = 1;
            for a = 1:2
                for b = 1:2
                    distAB = norm(ci{a} - cj{b});
                    if distAB < bestDist
                        bestDist = distAB;
                        bestA = a;
                        bestB = b;
                    end
                end
            end
            if bestDist <= cfg.linkThresholdMM
                idx = numel(edges) + 1;
                edges(idx).i = i;
                edges(idx).j = j;
                edges(idx).a = bestA;
                edges(idx).b = bestB;
                edges(idx).dist = bestDist;
            end
        end
    end

    % Sort ascending by distance and build a linear spanning path (degree <= 2)
    if ~isempty(edges)
        [~, order] = sort([edges.dist]);
        edges = edges(order);
    end

    compId = 1:n;
    halfUsed = false(n, 2);
    degree = zeros(n, 1);
    linkedHalf = zeros(n, 1);

    for k = 1:numel(edges)
        e = edges(k);
        if compId(e.i) == compId(e.j)
            continue;
        end
        if halfUsed(e.i, e.a) || halfUsed(e.j, e.b)
            continue;
        end
        if degree(e.i) >= 2 || degree(e.j) >= 2
            continue;
        end

        oldComp = compId(e.j);
        newComp = compId(e.i);
        compId(compId == oldComp) = newComp;

        halfUsed(e.i, e.a) = true;
        halfUsed(e.j, e.b) = true;
        degree(e.i) = degree(e.i) + 1;
        degree(e.j) = degree(e.j) + 1;

        linkedHalf(e.i) = e.a;
        linkedHalf(e.j) = e.b;
    end

    % Select the largest connected component
    uniqueComps = unique(compId);
    bestComp = uniqueComps(1);
    bestSize = 0;
    for c = uniqueComps
        sz = sum(compId == c);
        if sz > bestSize
            bestSize = sz;
            bestComp = c;
        end
    end

    members = find(compId == bestComp);
    if numel(members) == 1
        d = rightDominoes(members(1));
        u12 = normalizeVec(d.center2_mm - d.center1_mm);
        endsInfo = [ ...
            makeEndStruct(members(1), d.num1, d.center1_mm, -u12, d.center1_px), ...
            makeEndStruct(members(1), d.num2, d.center2_mm,  u12, d.center2_px) ...
        ];
        openEnds = [d.num1, d.num2];
        return;
    end

    endNodes = members(degree(members) == 1);
    if numel(endNodes) ~= 2
        maxD = -1;
        endNodes = [members(1), members(end)];
        for ii = 1:numel(members)
            for jj = (ii + 1):numel(members)
                distIJ = norm(rightDominoes(members(ii)).center_mm - rightDominoes(members(jj)).center_mm);
                if distIJ > maxD
                    maxD = distIJ;
                    endNodes = [members(ii), members(jj)];
                end
            end
        end
    end

    endsInfo = repmat(makeEndStruct(0, 0, [0, 0], [0, 1], [0, 0]), 1, 2);
    for p = 1:2
        domIdx = endNodes(p);
        d = rightDominoes(domIdx);
        aUsed = linkedHalf(domIdx);
        if aUsed == 0
            aUsed = 1;
        end
        aFree = 3 - aUsed;

        [valFree, cFreeMM, cFreePx] = getDominoHalf(d, aFree);
        [~, cUsedMM, ~] = getDominoHalf(d, aUsed);

        outDir = normalizeVec(cFreeMM - cUsedMM);
        endsInfo(p) = makeEndStruct(domIdx, valFree, cFreeMM, outDir, cFreePx);
    end

    openEnds = [endsInfo(1).value, endsInfo(2).value];
end

function endInfo = makeEndStruct(domIdx, value, halfCenterMM, outDirMM, halfCenterPx)
    endInfo = struct( ...
        'domIdx', domIdx, ...
        'value', value, ...
        'half_center_mm', halfCenterMM, ...
        'out_dir_mm', outDirMM, ...
        'half_center_px', halfCenterPx);
end

function [val, cMM, cPx] = getDominoHalf(d, halfIdx)
    if halfIdx == 1
        val = d.num1;
        cMM = d.center1_mm;
        cPx = d.center1_px;
    else
        val = d.num2;
        cMM = d.center2_mm;
        cPx = d.center2_px;
    end
end

function u = normalizeVec(v)
    n = norm(v);
    if n < 1e-9
        u = [1, 0];
    else
        u = v / n;
    end
end

