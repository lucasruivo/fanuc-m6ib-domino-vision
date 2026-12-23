function safeCloseComm(robCOMM)
% Safely closes the RobCOMM TCP connection.
    try
        if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
           ~isempty(robCOMM.handle) && isvalid(robCOMM.handle)
            Comm_Close(robCOMM);
            fprintf('Fanuc communication closed safely.\n');
        end
    catch ME
        warning('domino_game:CloseError', 'Error closing communication: %s', ME.message);
    end
end

