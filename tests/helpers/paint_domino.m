% PAINT_DOMINO Renders a synthetic domino top face (white, black pips) on IMG.
function img = paint_domino(img, plane, spec)
% spec = [X Y angleDeg valueA valueB]; angle = direction valueA -> valueB (world frame)
    c = spec(1:2);
    u = [cosd(spec(3)), sind(spec(3))];
    w = [-u(2), u(1)];
    L = [ 30  15; 30 -15; -30 -15; -30  15 ];
    corners = c + L(:, 1) * u + L(:, 2) * w;
    img = paint_polygon(img, mm2px(plane, corners), [235 235 235]);

    pattern = {[0 0], [-1 -1; 1 1], [-1 -1; 0 0; 1 1], [-1 -1; -1 1; 1 -1; 1 1], ...
               [-1 -1; -1 1; 1 -1; 1 1; 0 0]};
    halves = [-15, spec(4); 15, spec(5)];
    t = linspace(0, 2*pi, 24)';
    for h = 1:2
        halfC = c + halves(h, 1) * u;
        offs = pattern{halves(h, 2)} * 7;
        for p = 1:size(offs, 1)
            pc = halfC + offs(p, 1) * u + offs(p, 2) * w;
            circ = pc + 3.2 * [cos(t), sin(t)];
            img = paint_polygon(img, mm2px(plane, circ), [15 15 15]);
        end
    end
end
