function out = apply_homography(H, pts)
% APPLY_HOMOGRAPHY Maps N-by-2 points with a 3x3 homography (column-vector convention).
    n = size(pts, 1);
    p = [pts(:, 1:2), ones(n, 1)] * H.';
    out = p(:, 1:2) ./ p(:, 3);
end
