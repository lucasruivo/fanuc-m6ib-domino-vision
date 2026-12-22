function [openEnds, endsInfo, rightDominoes] = detect_board_chain(imgRight, offsetX, plane, cfg)
% DETECT_BOARD_CHAIN Reconstructs the domino chain on the assembly board and returns:
%   openEnds      : [end1, end2] pip values of the two open ends, or [] if the board is empty.
%   endsInfo      : 2-element struct array (domIdx, value, half_center_mm, out_dir_mm,
%                   half_center_px) describing each open end.
%   rightDominoes : every domino detected on the board.
%   plane         : pixel->mm map of the board domino TOP faces (planes.tableTop).
    rightDominoes = detect_dominoes(imgRight, offsetX, struct('levelMM', 0, 'plane', plane), cfg);
    n = numel(rightDominoes);

    if n == 0
        openEnds = [];
        endsInfo = struct([]);
        return;
    end

    if n == 1
        [openEnds, endsInfo] = single_domino_ends(rightDominoes(1), 1);
        return;
    end

    % Candidate links between half-dominoes of distinct pieces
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

    % Keep the largest connected component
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
        [openEnds, endsInfo] = single_domino_ends(rightDominoes(members(1)), members(1));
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

    endsInfo = repmat(make_end_struct(0, 0, [0, 0], [0, 1], [0, 0]), 1, 2);
    for p = 1:2
        domIdx = endNodes(p);
        d = rightDominoes(domIdx);
        aUsed = linkedHalf(domIdx);
        if aUsed == 0
            aUsed = 1;
        end
        aFree = 3 - aUsed;

        [valFree, cFreeMM, cFreePx] = get_domino_half(d, aFree);
        [~, cUsedMM, ~] = get_domino_half(d, aUsed);

        outDir = normalize_vec(cFreeMM - cUsedMM);
        endsInfo(p) = make_end_struct(domIdx, valFree, cFreeMM, outDir, cFreePx);
    end

    openEnds = [endsInfo(1).value, endsInfo(2).value];
end

function [openEnds, endsInfo] = single_domino_ends(d, domIdx)
    u12 = normalize_vec(d.center2_mm - d.center1_mm);
    endsInfo = [ ...
        make_end_struct(domIdx, d.num1, d.center1_mm, -u12, d.center1_px), ...
        make_end_struct(domIdx, d.num2, d.center2_mm,  u12, d.center2_px) ...
    ];
    openEnds = [d.num1, d.num2];
end

function endInfo = make_end_struct(domIdx, value, halfCenterMM, outDirMM, halfCenterPx)
    endInfo = struct( ...
        'domIdx', domIdx, ...
        'value', value, ...
        'half_center_mm', halfCenterMM, ...
        'out_dir_mm', outDirMM, ...
        'half_center_px', halfCenterPx);
end

function [val, cMM, cPx] = get_domino_half(d, halfIdx)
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
