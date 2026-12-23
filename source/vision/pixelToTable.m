function [x_mm, y_mm] = pixelToTable(x_px, y_px, tform)
% Projects image pixels to table coordinates (mm).
    ptsMM = transformPointsForward(tform, [x_px(:), y_px(:)]);
    x_mm = ptsMM(:, 1);
    y_mm = ptsMM(:, 2);
end

