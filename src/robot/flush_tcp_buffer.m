function flush_tcp_buffer(robCOMM)
% FLUSH_TCP_BUFFER Discards stale bytes left in the RobCOMM TCP buffer.
    if isstruct(robCOMM) && isfield(robCOMM, 'handle') && ...
       ~isempty(robCOMM.handle) && isvalid(robCOMM.handle) && ...
       robCOMM.handle.NumBytesAvailable > 0
        read(robCOMM.handle, robCOMM.handle.NumBytesAvailable);
    end
end
