function print_scene(scene)
% PRINT_SCENE Prints the detected game state in the Command Window.
    fprintf('\n--- Detected Board State ---\n');

    if isempty(scene.availablePieces) || height(scene.availablePieces) == 0
        fprintf('Bank (left): no valid pieces detected.\n');
    else
        fprintf('Bank (left): %d available piece(s) (Level = support height in mm):\n', ...
                height(scene.availablePieces));
        disp(scene.availablePieces);
        amb = [scene.leftDominoes.ambiguous];
        if any(amb)
            fprintf(['[WARNING] Height of piece(s) %s is ambiguous (two levels look alike); ' ...
                     'the higher level was assumed.\n'], mat2str(find(amb)));
        end
    end

    if isempty(scene.openEnds)
        fprintf('Board (right): empty [].\n');
    else
        fprintf('Board (right): %d piece(s), open ends = [%d, %d].\n', ...
                numel(scene.rightDominoes), scene.openEnds(1), scene.openEnds(2));
    end
end
