function hFig = updateVisualization(hFig, img, midX, leftDominoes, rightDominoes, openEnds, movePlan, cfg)
% UPDATEVISUALIZATION Updates the debug figure showing left bank, right board, and target move.
    if isempty(hFig) || ~ishandle(hFig)
        hFig = figure('Name', 'Fanuc Domino Game - Vision', 'NumberTitle', 'off');
    end
    figure(hFig);
    imshow(img);
    hold on;

    [imgH, ~, ~] = size(img);
    plot([midX, midX], [1, imgH], 'c--', 'LineWidth', 2);
    text(midX / 2, 22, 'LEFT: Available Pieces', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    text(midX + midX / 2, 22, 'RIGHT: Assembly Board', 'Color', 'c', ...
         'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');

    % Draw available pieces (left half)
    for i = 1:numel(leftDominoes)
        d = leftDominoes(i);
        color = 'y';
        if ~isempty(movePlan) && d.id == movePlan.piece.ID
            color = 'g';
        end
        plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
             '-', 'Color', color, 'LineWidth', 2);
        text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Draw current assembly (right half)
    for i = 1:numel(rightDominoes)
        d = rightDominoes(i);
        plot([d.center1_px(1), d.center2_px(1)], [d.center1_px(2), d.center2_px(2)], ...
             'm-', 'LineWidth', 2);
        text(d.center1_px(1), d.center1_px(2), num2str(d.num1), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'r', 'HorizontalAlignment', 'center');
        text(d.center2_px(1), d.center2_px(2), num2str(d.num2), 'Color', 'w', ...
             'FontWeight', 'bold', 'BackgroundColor', 'b', 'HorizontalAlignment', 'center');
    end

    % Draw planned target placement
    if ~isempty(movePlan)
        plot(movePlan.targetPx(1), movePlan.targetPx(2), 'g+', 'MarkerSize', 14, 'LineWidth', 2);
        plot([movePlan.c1Px(1), movePlan.c2Px(1)], [movePlan.c1Px(2), movePlan.c2Px(2)], ...
             'g-', 'LineWidth', 3);
        text(movePlan.targetPx(1), movePlan.targetPx(2) - 24, ...
             sprintf('TARGET [%d|%d]', movePlan.piece.ValueA, movePlan.piece.ValueB), ...
             'Color', 'g', 'FontWeight', 'bold', 'BackgroundColor', 'k', 'HorizontalAlignment', 'center');
    end

    if isempty(openEnds)
        titleStr = sprintf('Empty board [] | Bank pieces: %d', numel(leftDominoes));
    else
        titleStr = sprintf('Open ends: [%d, %d] | Bank pieces: %d', ...
                           openEnds(1), openEnds(2), numel(leftDominoes));
    end
    if cfg.simulationMode
        titleStr = ['[SIMULATION] ' titleStr];
    end
    title(titleStr, 'FontSize', 12);
    hold off;
    drawnow;
end

