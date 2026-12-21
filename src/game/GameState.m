classdef GameState < handle
% GAMESTATE Mutable state shared by the turn loop (handle class, passed by reference).
    properties
        consecutivePasses = 0     % consecutive turns without a robot move
        hFig              = []    % handle of the vision figure
        turn              = 0     % number of robot turns requested
    end
end
