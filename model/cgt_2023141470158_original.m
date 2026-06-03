clear;
clc;
%% cart-pole properties
global M m l1 l2 g K_LQR

M  = 1;      % cart mass 0158@1
m  = 1;      % mass of each pole  0158@1
l1 = 0.5;      % lower pole length 0158@8
l2 = 0.8;      % upper pole length 0158@5
g  = 9.81;     % gravity

wheel_damping = 1e-5;
joint_damping = 1e-5;

%% cart-pole initial condition
x_0 = 0;
y_0 = 0.125;

q_0 = 10;       % deg, lower pole initial joint angle
q_1 = -10;       % deg, upper pole relative initial joint angle

% Absolute angles used by LQR model
theta1_0 = q_0;
theta2_0 = q_0 + q_1;

%% Controllers
LQR  = 1;
NMPC = 0;

global NMPC_U_PREV FORCE_SIGN_NMPC
NMPC_U_PREV = [];

% Force direction convention:
% FORCE_SIGN_NMPC = 1:
%   Simscape positive force direction is same as theoretical model.
%
% FORCE_SIGN_NMPC = -1:
%   Simscape positive force direction is opposite to theoretical model.
%
% If your previous test showed that standard LQR sign directly flies away,
% while the opposite sign is better, use FORCE_SIGN_NMPC = -1.
FORCE_SIGN_NMPC = 1;

if LQR
    K_LQR = cartPoleLQR;
end

fprintf('\nController setting:\n');
fprintf(' LQR  = %d\n', LQR);
fprintf(' NMPC = %d\n', NMPC);
fprintf(' FORCE_SIGN_NMPC = %d\n', FORCE_SIGN_NMPC);
fprintf(' NMPC input states must be [x; dx; theta1; dtheta1; theta2; dtheta2]\n');
fprintf(' theta1/theta2 must use the model sign convention.\n');

