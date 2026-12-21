function ptsPx = mm2px(plane, ptsMM)
% MM2PX Converts N-by-2 robot world XY (mm) on PLANE to full-frame pixel coordinates.
    ptsPx = apply_homography(plane.Hinv, ptsMM);
end
