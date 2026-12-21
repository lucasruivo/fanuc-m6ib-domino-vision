%% test_fanuc_comm.m
% Standalone Fanuc RobCOMM test: reads the pose, performs the mandatory joint move, a safe
% +20 mm Cartesian lift and opens/closes the pneumatic gripper.
% Controller IP, port and gripper scheme come from create_config (single source of truth).

clear; close all; clc;

repoDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(repoDir, 'src')));
addpath(fullfile(repoDir, 'fanuctoolbox'));

cfg = create_config(struct());

% 1. Connect to RobCOMM
robCOMM = Comm_Open(cfg.robotPort, cfg.robotIP);
cleanupObj = onCleanup(@() safe_close_comm(robCOMM));

% 2. Read the current pose to verify communication
j = Get_Joints(robCOMM);
pos = Get_Cart_Abs(robCOMM);
disp('Current joints (deg):'); disp(j);
disp('Current Cartesian pose [X Y Z; W P R]:'); disp(pos);

% 3. MANDATORY IN ROBCOMM: execute a joint move first
Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, cfg.jointSpeed, 1);
WaitForFanucToStop(robCOMM);

% 4. Safe Cartesian lift (+20 mm in Z)
pos = Get_Cart_Abs(robCOMM);          % pos(1,:) = [X Y Z], pos(2,:) = [W P R]
Mov_Cart_Abs(robCOMM, pos(1, 1), pos(1, 2), pos(1, 3) + 20, ...
             pos(2, 1), pos(2, 2), pos(2, 3), 0, 1, 1, 0, 0, 0, 1, cfg.jointSpeed, 1);
WaitForFanucToStop(robCOMM);

% 5. Pneumatic gripper (same scheme as the game)
Gripper_Open(robCOMM, cfg.gripperRobotId);
pause(1);
Gripper_Close(robCOMM, cfg.gripperRobotId);
