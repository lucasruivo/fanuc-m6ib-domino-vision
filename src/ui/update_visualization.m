function hFig = update_visualization(hFig, scene, movePlan, status, cfg)
% UPDATE_VISUALIZATION Draws the detected scene, the planned target and the turn status
%   on the vision figure.
    if isempty(hFig) || ~ishandle(hFig)
        hFig = figure('Name', [cfg.projectName ' - Vision'], 'NumberTitle', 'off');
    end
    figure(hFig);
    imshow(scene.img);
    hold on;

    midX = scene.midX;
    imgH = scene.imgSize(1);
    plot([midX, midX], [1, imgH], 'c--', 'LineWidth', 2);
    text(midX / 2, 22, 'LEFT: Piece bank (variable height)', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    text(midX + midX / 2, 22, 'RIGHT: Board (table)', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');

    % Available pieces (left half), annotated with their support level
    for i = 1:numel(scene.leftDominoes)
        d = scene.leftDominoes(i);
        color = 'y';
        if ~isempty(movePlan) && d.id == movePlan.piece.ID
            color = 'g';
        end
        draw_domino(d, color);
        text(d.center_px(1), d.center_px(2) + 26, sprintf('+%.0f mm', d.levelMM), ...
             'Color', color, 'FontSize', 9, 'FontWeight', 'bold', 'BackgroundColor', 'k', ...
             'HorizontalAlignment', 'center');
    end

    % Current assembly (right half)
    for i = 1:numel(scene.rightDominoes)
        draw_domino(scene.rightDominoes(i), 'm');
    end

    % Planned target placement
    if ~isempty(movePlan)
        plot(movePlan.targetPx(1), movePlan.targetPx(2), 'g+', 'MarkerSize', 14, 'LineWidth', 2);
        plot([movePlan.c1Px(1), movePlan.c2Px(1)], [movePlan.c1Px(2), movePlan.c2Px(2)], ...
             'g-', 'LineWidth', 3);
        text(movePlan.targetPx(1), movePlan.targetPx(2) - 24, ...
             sprintf('TARGET [%d|%d]', movePlan.piece.ValueA, movePlan.piece.ValueB), ...
             'Color', 'g', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    end

    if isempty(scene.openEnds)
        titleStr = sprintf('Empty board [] | Bank pieces: %d', numel(scene.leftDominoes));
    else
        titleStr = sprintf('Open ends: [%d, %d] | Bank pieces: %d', ...
                           scene.openEnds(1), scene.openEnds(2), numel(scene.leftDominoes));
    end
    titleStr = sprintf('%s | status: %s', titleStr, status);
    if cfg.simulationMode
        titleStr = ['[SIMULATION] ' titleStr];
    end
    title(titleStr, 'FontSize', 12);
    hold off;
    drawnow;
end

function draw_domino(d, color)
    plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
         '-', 'Color', color, 'LineWidth', 2);
    text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
         'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
    text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
         'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
end
