function safe_retract(robCOMM, retract, cfg)
% SAFE_RETRACT Error recovery: lifts the tool vertically and retracts it out of the
%   camera field of view so the workspace is clear after a failed motion.
%   Raises an error if the robot cannot be moved (e.g. lost communication).
    flush_tcp_buffer(robCOMM);
    retract_out_of_view(robCOMM, retract, cfg);
end
