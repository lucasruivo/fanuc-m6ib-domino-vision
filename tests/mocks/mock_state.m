function varargout = mock_state(op, val)
% MOCK_STATE State and call log of the fake Fanuc used by tests/test_turn_flow_mock.m.
%   ops: 'get' | 'set' | 'log' | 'getlog' | 'reset' | 'failafter' (throw on the N-th Cartesian move)
    persistent st log failAfter
    if isempty(st)
        st = struct('xyz', [400 0 245], 'wpr', [179.2 -0.4 -89], 'j', [0 0 0 0 0 0]);
        log = {};
        failAfter = Inf;
    end
    switch op
        case 'get',       varargout{1} = st;
        case 'set',       st = val;
        case 'log',       log{end+1} = val; %#ok<AGROW>
        case 'getlog',    varargout{1} = log;
        case 'reset',     log = {}; failAfter = Inf;
        case 'failafter', failAfter = val;
        case 'tick'       % called by Mov_Cart_Abs: true when this move must fail
            failAfter = failAfter - 1;
            varargout{1} = (failAfter == 0);
    end
end
