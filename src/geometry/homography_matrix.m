function H = homography_matrix(tform)
% HOMOGRAPHY_MATRIX Extracts the 3x3 matrix H of a projective transform such that
%   [x; y; 1] ~ H * [u; v; 1]  (column-vector convention).
%   The matrix convention differs between MATLAB geometric-transform classes, so the
%   candidate is validated against transformPointsForward before being returned.
    if isprop(tform, 'A')
        M = tform.A;
    elseif isprop(tform, 'T')
        M = tform.T.';
    else
        error('homography_matrix:BadTransform', 'Unsupported transform class %s.', class(tform));
    end

    samples = [100 100; 1000 200; 640 700; 300 450];
    ref = transformPointsForward(tform, samples);
    tol = 1e-6 * max(1, max(abs(ref(:))));

    candidates = {M, M.'};
    for k = 1:numel(candidates)
        test = apply_homography(candidates{k}, samples);
        if max(abs(test(:) - ref(:))) < tol
            H = candidates{k};
            return;
        end
    end
    error('homography_matrix:ConventionMismatch', ...
          'Could not match the transform matrix with transformPointsForward.');
end
