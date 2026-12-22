function safeCloseComm(robCOMM)
% SAFECLOSECOMM Safely closes the Fanuc TCP/IP connection (used by onCleanup).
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

