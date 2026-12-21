function [robCOMM, retract, cleanupObj] = robot_connect(cfg, planes, cameraParams)
% ROBOT_CONNECT Opens the RobCOMM TCP link, performs the mandatory initial joint move and
%   parks the robot outside the camera field of view with an untwisted J6.
%   Keep CLEANUPOBJ alive in the caller: the connection is closed when it is cleared.
    fprintf('Connecting to Fanuc controller (%s:%d)...\n', cfg.robotIP, cfg.robotPort);
    robCOMM = Comm_Open(cfg.robotPort, cfg.robotIP);
    cleanupObj = onCleanup(@() safe_close_comm(robCOMM));

    jInit   = Get_Joints(robCOMM);
    posInit = Get_Cart_Abs(robCOMM);
    if isempty(jInit) || numel(jInit) ~= 6 || isempty(posInit) || size(posInit, 1) < 2
        error('domino_game:RobotReadFailed', ...
              'Failed to read initial joints or Cartesian pose from the Fanuc controller.');
    end

    % Neutral untwisted J6 within [-180, +180] deg protects the pneumatic air hoses
    jStart = jInit;
    jStart(6) = wrap_angle_180(jInit(6));

    % Mandatory in RobCOMM: execute a joint move before any Cartesian move
    move_joints_safe(robCOMM, jStart, cfg);

    retract = configure_retract_pose(robCOMM, jStart, posInit, planes, cameraParams, cfg);
    retract_out_of_view(robCOMM, retract, cfg);
end
