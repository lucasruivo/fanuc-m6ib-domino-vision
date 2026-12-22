% PAINT_POLYGON Fills the polygon PTSPX (N-by-2 pixels) of IMG with the colour RGB.
function img = paint_polygon(img, ptsPx, rgb)
    mask = poly2mask(ptsPx(:, 1), ptsPx(:, 2), size(img, 1), size(img, 2));
    for c = 1:3
        ch = img(:, :, c);
        ch(mask) = rgb(c);
        img(:, :, c) = ch;
    end
end
