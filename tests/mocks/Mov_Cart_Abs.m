function Mov_Cart_Abs(~,X,Y,Z,W,P,R,~,~,~,~,~,~,~,~,~)
% Fake Mov_Cart_Abs: records the move and optionally raises an error (see mock_state).
    if mock_state('tick')
        error('mock:MoveFailed', 'Simulated robot failure.');
    end
    s = mock_state('get'); s.xyz = [X Y Z]; s.wpr = [W P R]; mock_state('set', s);
    mock_state('log', sprintf('MOVE %.1f %.1f %.1f', X, Y, Z));
end
