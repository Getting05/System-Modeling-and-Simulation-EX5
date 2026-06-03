function Fx = NMPCControl(states)
%% ============================================================
%  Nonlinear MPC Controller for Double Cart-Pole
%
%  Required state order:
%  states = [x; dx; theta1; dtheta1; theta2; dtheta2]
%
%  theta1  : lower pole absolute angle
%  dtheta1 : lower pole absolute angular velocity
%  theta2  : upper pole absolute angle
%  dtheta2 : upper pole absolute angular velocity
%
%  Important:
%  The angles entering this controller must follow the same sign convention
%  as the nonlinear dynamics model:
%
%  theta > 0 means pole top moves toward +X direction.
%
%  If your Simscape angle output is opposite, add Gain = -1 before this
%  controller for theta1, dtheta1, theta2, dtheta2.
%% ============================================================

global M m l1 l2 g
global NMPC_U_PREV FORCE_SIGN_NMPC

%% ---------- Basic checks ----------
X0 = states(:);

if numel(X0) ~= 6
    error('NMPCControl: states must be a 6x1 vector: [x; dx; theta1; dtheta1; theta2; dtheta2].');
end

if isempty(FORCE_SIGN_NMPC)
    FORCE_SIGN_NMPC = 1;
end

%% ---------- NMPC parameters ----------
% Prediction horizon
N  = 12;        % horizon steps
dt = 0.02;      % prediction sample time, second

% Force limit sent to Simscape
u_max = 120;    % N, adjust according to your Simscape model

% Desired state
X_des = zeros(6,1);

% Cost weights
% State order:
% [x; dx; theta1; dtheta1; theta2; dtheta2]
Q  = diag([2, 8, 1200, 120, 2500, 250]);
Qf = 8 * Q;

R  = 0.01;      % force penalty
Rd = 0.05;      % force variation penalty

%% ---------- Warm start ----------
if isempty(NMPC_U_PREV) || numel(NMPC_U_PREV) ~= N
    U0 = zeros(N,1);
else
    % Shift previous optimal solution
    U0 = [NMPC_U_PREV(2:end); NMPC_U_PREV(end)];
end

lb = -u_max * ones(N,1);
ub =  u_max * ones(N,1);

%% ---------- Optimization options ----------
options = optimoptions('fmincon', ...
    'Display', 'none', ...
    'Algorithm', 'sqp', ...
    'MaxIterations', 25, ...
    'MaxFunctionEvaluations', 2000, ...
    'OptimalityTolerance', 1e-3, ...
    'StepTolerance', 1e-4);

%% ---------- Solve NMPC ----------
try
    [U_opt, ~, exitflag] = fmincon( ...
        @(U) nmpcCost(U, X0, X_des, N, dt, Q, Qf, R, Rd), ...
        U0, [], [], [], [], lb, ub, [], options);

    if exitflag <= 0
        % If solver fails, use warm-start first action
        U_opt = U0;
    end

catch ME
    warning('NMPC failed: %s. Use previous control sequence.', ME.message);
    U_opt = U0;
end

Fx = U_opt(1);

% Saturation for safety
Fx = min(max(Fx, -u_max), u_max);

% Save solution for next step
NMPC_U_PREV = U_opt;

end


%% ============================================================
%  NMPC cost function
%% ============================================================
function J = nmpcCost(U, X0, X_des, N, dt, Q, Qf, R, Rd)

X = X0;
J = 0;

u_last = 0;

for k = 1:N
    u = U(k);

    % Nonlinear prediction
    X = rk4Step(@doubleCartPoleDynamicsNL, X, u, dt);

    % Error
    e = X - X_des;

    % Wrap angles to [-pi, pi]
    e(3) = wrapToPiLocal(e(3));
    e(5) = wrapToPiLocal(e(5));

    % Stage cost
    J = J + e' * Q * e + R * u^2 + Rd * (u - u_last)^2;

    u_last = u;
end

% Terminal cost
eT = X - X_des;
eT(3) = wrapToPiLocal(eT(3));
eT(5) = wrapToPiLocal(eT(5));

J = J + eT' * Qf * eT;

end


%% ============================================================
%  Nonlinear double cart-pole dynamics
%
%  X = [x; dx; theta1; dtheta1; theta2; dtheta2]
%% ============================================================
function dX = doubleCartPoleDynamicsNL(X, Fx)

global M m l1 l2 g
global FORCE_SIGN_NMPC

%% State
x       = X(1);
dx      = X(2);
theta1  = X(3);
dtheta1 = X(4);
theta2  = X(5);
dtheta2 = X(6);

%% Parameters
a1 = l1 / 2;
a2 = l2 / 2;

J1 = (1/12) * m * l1^2;
J2 = (1/12) * m * l2^2;

A0 = M + m + m;

B1 = m*a1 + m*l1;
B2 = m*a2;

C1  = m*a1^2 + J1 + m*l1^2;
C2  = m*a2^2 + J2;
C12 = m*l1*a2;

%% Force direction mapping
% Fx is the force signal sent to Simscape.
% The theoretical nonlinear model uses u_model.
%
% FORCE_SIGN_NMPC =  1: Simscape positive force is same as model positive force.
% FORCE_SIGN_NMPC = -1: Simscape positive force is opposite to model positive force.
u_model = FORCE_SIGN_NMPC * Fx;

%% Mass matrix D(q)
Dmat = [A0,                 B1*cos(theta1),                      B2*cos(theta2);
        B1*cos(theta1),     C1,                                  C12*cos(theta1 - theta2);
        B2*cos(theta2),     C12*cos(theta1 - theta2),             C2];

%% Nonlinear terms H(q,dq)
H = [ -B1*sin(theta1)*dtheta1^2 - B2*sin(theta2)*dtheta2^2;
       C12*sin(theta1 - theta2)*dtheta2^2 - B1*g*sin(theta1);
      -C12*sin(theta1 - theta2)*dtheta1^2 - B2*g*sin(theta2)];

U = [u_model; 0; 0];

qdd = Dmat \ (U - H);

ddx      = qdd(1);
ddtheta1 = qdd(2);
ddtheta2 = qdd(3);

dX = [dx;
      ddx;
      dtheta1;
      ddtheta1;
      dtheta2;
      ddtheta2];

end


%% ============================================================
%  RK4 integration
%% ============================================================
function X_next = rk4Step(f, X, u, dt)

k1 = f(X, u);
k2 = f(X + 0.5*dt*k1, u);
k3 = f(X + 0.5*dt*k2, u);
k4 = f(X + dt*k3, u);

X_next = X + dt/6 * (k1 + 2*k2 + 2*k3 + k4);

end


%% ============================================================
%  Local angle wrapping
%% ============================================================
function a = wrapToPiLocal(a)

a = mod(a + pi, 2*pi) - pi;

end