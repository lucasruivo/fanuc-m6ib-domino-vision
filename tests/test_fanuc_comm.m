% Basic Fanuc RobCOMM connection, motion, and gripper test.

clear; close all; clc; clear robCOMM;

repoDir = fileparts(fileparts(mfilename('fullpath')));
if isempty(repoDir), repoDir = pwd; end
addpath(fullfile(repoDir, 'fanuctoolbox'));

% Connect
robotIP = '192.168.0.230';
robCOMM = Comm_Open(4900, robotIP);
cleanupObj = onCleanup(@() Comm_Close(robCOMM));

% Read current pose
j = Get_Joints(robCOMM);
pos = Get_Cart_Abs(robCOMM);
disp('Current joints (deg):'); disp(j);
disp('Current Cartesian pose [X Y Z; W P R]:'); disp(pos);

% Initial joint move (required by RobCOMM)
Mov_Joints(robCOMM, j(1), j(2), j(3), j(4), j(5), j(6), 0, 200, 1);
WaitForFanucToStop(robCOMM);

% Test +20 mm Z lift
pos = Get_Cart_Abs(robCOMM);
Mov_Cart_Abs(robCOMM, pos(1, 1), pos(1, 2), pos(1, 3) + 20, ...
             pos(2, 1), pos(2, 2), pos(2, 3), 0, 1, 1, 0, 0, 0, 1, 200, 1);
WaitForFanucToStop(robCOMM);

% Test gripper
Gripper_Open(robCOMM, 1);
pause(1);
Gripper_Close(robCOMM, 1);

Comm_Close(robCOMM);
