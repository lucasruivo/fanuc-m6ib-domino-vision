function safe_close_comm(robCOMM)
% SAFE_CLOSE_COMM Closes the RobCOMM TCP connection, never raising an error.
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
