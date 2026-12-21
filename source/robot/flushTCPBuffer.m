function flushTCPBuffer(robCOMM)
% FLUSHTCPBUFFER Drains any unread bytes from the RobCOMM TCP client buffer.
    if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
       ~isempty(robCOMM.handle) && isvalid(robCOMM.handle) && ...
       robCOMM.handle.NumBytesAvailable > 0
        read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
    end
end

