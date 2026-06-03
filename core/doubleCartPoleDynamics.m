function dX = doubleCartPoleDynamics(X, force, p)
%DOUBLECARTPOLEDYNAMICS Nonlinear double-cart-pole state derivative.
%
% X = [x; dx; theta1; dtheta1; theta2; dtheta2].
% force is the force sent to the simulated physical plant, including any
% externally imposed disturbance.

X = X(:);
theta1 = X(3);
dtheta1 = X(4);
theta2 = X(5);
dtheta2 = X(6);

a1 = p.l1/2;
a2 = p.l2/2;
J1 = (1/12)*p.m*p.l1^2;
J2 = (1/12)*p.m*p.l2^2;

A0 = p.M + 2*p.m;
B1 = p.m*a1 + p.m*p.l1;
B2 = p.m*a2;
C1 = p.m*a1^2 + J1 + p.m*p.l1^2;
C2 = p.m*a2^2 + J2;
C12 = p.m*p.l1*a2;

if isfield(p, 'forceSign')
    uModel = p.forceSign*force;
else
    uModel = force;
end

Dmat = [A0,             B1*cos(theta1),                  B2*cos(theta2);
        B1*cos(theta1), C1,                              C12*cos(theta1-theta2);
        B2*cos(theta2), C12*cos(theta1-theta2),          C2];

H = [-B1*sin(theta1)*dtheta1^2 - B2*sin(theta2)*dtheta2^2;
      C12*sin(theta1-theta2)*dtheta2^2 - B1*p.g*sin(theta1);
     -C12*sin(theta1-theta2)*dtheta1^2 - B2*p.g*sin(theta2)];

qdd = Dmat \ ([uModel; 0; 0] - H);

dX = [X(2);
      qdd(1);
      X(4);
      qdd(2);
      X(6);
      qdd(3)];
end
