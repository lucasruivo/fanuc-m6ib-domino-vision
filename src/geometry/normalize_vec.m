function u = normalize_vec(v)
% NORMALIZE_VEC Unit vector of V (returns [1 0] for a null vector).
    n = norm(v);
    if n < 1e-9
        u = [1, 0];
    else
        u = v / n;
    end
end
