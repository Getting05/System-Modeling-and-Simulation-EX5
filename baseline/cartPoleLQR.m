function K = cartPoleLQR
global M m l1 l2 g

%% ============================================================
%  Double Cart-Pole LQR
%
%  State definition:
%  X = [x; dx; theta1; dtheta1; theta2; dtheta2]
%
%  theta1 = q0
%  theta2 = q0 + q1
%
%  Control input:
%  u = Fx, horizontal force applied to the cart
%% Parameters
a1 = l1 / 2;
a2 = l2 / 2;

% Moment of inertia of uniform slender rods about their own COM
J1 = (1/12) * m * l1^2;
J2 = (1/12) * m * l2^2;


%% Compact dynamic coefficients
A0 = M + m + m;

B1 = m*a1 + m*l1;
B2 = m*a2;

C1  = m*a1^2 + J1 + m*l1^2;
C2  = m*a2^2 + J2;
C12 = m*l1*a2;

%% Linearized mass matrix around theta1 = 0, theta2 = 0
D0 = [A0, B1,  B2;
      B1, C1,  C12;
      B2, C12, C2];


Lambda = D0 \ eye(3);


%% State-space model
% X = [x; dx; theta1; dtheta1; theta2; dtheta2]

A = zeros(6,6);
B = zeros(6,1);

% Kinematic relations
A(1,2) = 1;
A(3,4) = 1;
A(5,6) = 1;

% Dynamic relations:
% [ddx; ddtheta1; ddtheta2]
% = Lambda * [u; B1*g*theta1; B2*g*theta2]

A(2,3) = Lambda(1,2) * B1 * g;
A(2,5) = Lambda(1,3) * B2 * g;

A(4,3) = Lambda(2,2) * B1 * g;
A(4,5) = Lambda(2,3) * B2 * g;

A(6,3) = Lambda(3,2) * B1 * g;
A(6,5) = Lambda(3,3) * B2 * g;

B(2) = Lambda(1,1);
B(4) = Lambda(2,1);
B(6) = Lambda(3,1);

C = eye(6);
D = zeros(6,1);


%% Open-loop diagnostics
eig_A = eig(A);
ctrb_rank = rank(ctrb(A,B));




%% Build state-space system
double_cartpole = ss(A, B, C, D);

%% LQR weights
% State order:
% [x; dx; theta1; dtheta1; theta2; dtheta2]
Q = diag([10, 30, 1500, 150, 2500, 250]);
R = 2;


%% Solve LQR
K = lqr(double_cartpole, Q, R);


%% Closed-loop diagnostics
Acl = A - B*K;
eig_Acl = eig(Acl);



%% Also check the opposite sign
Acl_wrong_sign = A + B*K;
eig_wrong = eig(Acl_wrong_sign);


end