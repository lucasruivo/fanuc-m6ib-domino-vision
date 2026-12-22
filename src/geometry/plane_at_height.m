function plane = plane_at_height(H0, K, heightMM)
% PLANE_AT_HEIGHT Pixel <-> robot-mm maps for a horizontal plane at HEIGHTMM above the
%   calibration (table) plane, derived from the table homography and the camera intrinsics.
%
%   H0 : 3x3 table-plane homography, pixels -> robot XY mm  (column convention)
%   K  : 3x3 camera intrinsic matrix  [fx s cx; 0 fy cy; 0 0 1]
%
%   Model: a world point (X, Y, h) projects to  K*(r1*X + r2*Y + r3*h + t).
%   For h = 0 this is the inverse of H0 (so the table plane is reproduced exactly);
%   r1, r2, t come from K \ inv(H0) and r3 = r1 x r2.
%
%   Returns struct with fields H (px -> mm), Hinv (mm -> px) and heightMM.
    G0 = inv(H0);                                   % mm -> px on the table plane
    M  = K \ G0;                                    % ~ [r1 r2 t] up to scale
    s  = 2 / (norm(M(:, 1)) + norm(M(:, 2)));
    M  = M * s;
    if M(3, 3) < 0                                  % the plane must lie in front of the camera
        M = -M;
    end
    r1 = M(:, 1);
    r2 = M(:, 2);
    t  = M(:, 3);
    r3 = cross(r1, r2);
    r3 = r3 / norm(r3);                             % world +Z (up) in camera coordinates

    Gh = K * [r1, r2, heightMM * r3 + t];
    plane = struct('H', inv(Gh), 'Hinv', Gh, 'heightMM', heightMM);
end
