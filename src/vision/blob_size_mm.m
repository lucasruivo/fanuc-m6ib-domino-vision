function [lengthMM, widthMM] = blob_size_mm(centerPx, halfLongPx, halfShortPx, longAxis, shortAxis, plane)
% BLOB_SIZE_MM Real-world length and width (mm) of a rectangular blob described by its
%   full-frame pixel centre, half-extents along the long/short axes and axis directions.
    pL = px2mm(plane, [centerPx - halfLongPx  * longAxis;  centerPx + halfLongPx  * longAxis]);
    pC = px2mm(plane, [centerPx - halfShortPx * shortAxis; centerPx + halfShortPx * shortAxis]);
    lengthMM = hypot(pL(2, 1) - pL(1, 1), pL(2, 2) - pL(1, 2));
    widthMM  = hypot(pC(2, 1) - pC(1, 1), pC(2, 2) - pC(1, 2));
end
