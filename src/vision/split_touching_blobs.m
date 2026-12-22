function bwSplit = split_touching_blobs(bwSolid, offsetX, candidates, cfg)
% SPLIT_TOUCHING_BLOBS Splits oversized connected blobs (two dominoes pushed flush together).
%   candidates: struct array (levelMM, plane) of possible domino-top planes. A blob is only
%   split when it is oversized under EVERY candidate plane.
    bwSplit = bwSolid;
    [L, n] = bwlabel(bwSolid);
    if n == 0
        return;
    end

    stats = regionprops(L, 'Centroid', 'Orientation', 'MajorAxisLength', 'MinorAxisLength');
    rectFactor = sqrt(3) / 2;
    scale = 1 + cfg.bank.sizeBias;

    for k = 1:n
        cFull = stats(k).Centroid + [offsetX, 0];
        ori   = stats(k).Orientation;
        a     = (stats(k).MajorAxisLength / 2) * rectFactor;
        b     = (stats(k).MinorAxisLength / 2) * rectFactor;

        longAxis  = [cosd(ori), -sind(ori)];
        shortAxis = [sind(ori),  cosd(ori)];

        singleOK = false;
        pairOK   = false;
        for ci = 1:numel(candidates)
            [lengthMM, widthMM] = blob_size_mm(cFull, a, b, longAxis, shortAxis, candidates(ci).plane);
            lengthMM = lengthMM / scale;
            widthMM  = widthMM / scale;
            if lengthMM <= cfg.dominoLengthMM + cfg.dominoTolMM && ...
               widthMM  <= cfg.dominoWidthMM  + cfg.dominoTolMM
                singleOK = true;
            end
            if abs(lengthMM - 2 * cfg.dominoLengthMM) <= 2 * cfg.dominoTolMM && ...
               abs(widthMM - cfg.dominoWidthMM) <= cfg.dominoTolMM
                pairOK = true;
            end
        end
        if singleOK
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

        % Collinear pair pushed flush end-to-end (~120x30 mm): bisect along the midpoint
        if ~didSplit && pairOK
            [ys, xs] = find(blobMask);
            cLocal = stats(k).Centroid;
            proj = (xs - cLocal(1)) * longAxis(1) + (ys - cLocal(2)) * longAxis(2);
            cut = abs(proj) <= 1.5;
            cutIdx = sub2ind(size(bwSplit), ys(cut), xs(cut));
            bwSplit(cutIdx) = false;
        end
    end
end
