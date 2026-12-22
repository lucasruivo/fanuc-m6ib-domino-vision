function ptsMM = px2mm(plane, ptsPx)
% PX2MM Converts N-by-2 full-frame pixel coordinates to robot world XY (mm) on PLANE.
    ptsMM = apply_homography(plane.H, ptsPx);
end
