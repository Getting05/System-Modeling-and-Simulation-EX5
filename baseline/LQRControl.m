function Fx = LQRControl(states)

global K_LQR

%% states definition:
% states = [x; dx; theta1; dtheta1; theta2; dtheta2]
%
% theta1 = q0
% dtheta1 = w0
% theta2 = q0 + q1
% dtheta2 = w0 + w1

%% desired commands:
X_des = zeros(6,1);

%% control law:
% MATLAB lqr gives K for u = -K*x.
% Since X_des = 0:
% Fx = K_LQR * (X_des - states) = -K_LQR * states.
Fx =  K_LQR * (X_des - states);

end