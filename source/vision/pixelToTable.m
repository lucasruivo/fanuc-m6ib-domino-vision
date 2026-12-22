function [x_mm, y_mm] = pixelToTable(x_px, y_px, tform)
% PIXELTOTABLE Converts full-frame pixel coordinates to robot world millimeters.
    ptsMM = transformPointsForward(tform, [x_px(:), y_px(:)]);
    x_mm = ptsMM(:, 1);
    y_mm = ptsMM(:, 2);
end

