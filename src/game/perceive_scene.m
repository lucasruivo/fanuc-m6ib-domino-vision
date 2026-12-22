function scene = perceive_scene(ctx)
% PERCEIVE_SCENE Captures an undistorted frame and detects the whole game state.
%   Left image half  : piece bank. Pieces may rest on black supports, so each one gets a
%                      height level (see detect_dominoes) and a position computed on that plane.
%   Right image half : assembly board, directly on the table.
%
%   scene fields: img, imgSize, midX, availablePieces (table), leftDominoes,
%   openEnds, endsInfo, rightDominoes.
    cfg    = ctx.cfg;
    planes = ctx.planes;

    img = camera_snapshot(ctx.cam, ctx.cameraParams);
    [imgH, imgW, ~] = size(img);
    midX = floor(imgW / 2);
    imgLeft  = img(:, 1:midX, :);
    imgRight = img(:, midX+1:end, :);

    leftDominoes = detect_dominoes(imgLeft, 0, planes.bank, cfg);
    [openEnds, endsInfo, rightDominoes] = detect_board_chain(imgRight, midX, planes.tableTop, cfg);

    scene = struct( ...
        'img', img, ...
        'imgSize', [imgH, imgW], ...
        'midX', midX, ...
        'availablePieces', bank_table(leftDominoes), ...
        'leftDominoes', leftDominoes, ...
        'openEnds', openEnds, ...
        'endsInfo', endsInfo, ...
        'rightDominoes', rightDominoes);
end

function piecesTable = bank_table(dominoes)
    names = {'ID', 'ValueA', 'ValueB', 'X_px', 'Y_px', 'X_mm', 'Y_mm', 'Angle', 'Level', 'LevelGap'};
    if isempty(dominoes)
        piecesTable = table([], [], [], [], [], [], [], [], [], [], 'VariableNames', names);
        return;
    end
    cPx = vertcat(dominoes.center_px);
    cMM = vertcat(dominoes.center_mm);
    piecesTable = table([dominoes.id]', [dominoes.num1]', [dominoes.num2]', ...
                        cPx(:, 1), cPx(:, 2), cMM(:, 1), cMM(:, 2), [dominoes.angle_mm]', ...
                        [dominoes.levelMM]', [dominoes.levelGap]', ...
                        'VariableNames', names);
end
