function flushTCPBuffer(robCOMM)
% Clears unread bytes from the RobCOMM TCP buffer.
    if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
       ~isempty(robCOMM.handle) && isvalid(robCOMM.handle) && ...
       robCOMM.handle.NumBytesAvailable > 0
        read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
    end
end

