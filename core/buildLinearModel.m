function [A, B, C, D] = buildLinearModel(p)
%BUILDLINEARMODEL Linearized state-space model about the upright equilibrium.
%
% The formulation is consistent with the model used by cartPoleLQR.m.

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

D0 = [A0, B1, B2;
      B1, C1, C12;
      B2, C12, C2];

Lambda = D0 \ eye(3);

A = zeros(6,6);
B = zeros(6,1);
A(1,2) = 1;
A(3,4) = 1;
A(5,6) = 1;
A(2,3) = Lambda(1,2)*B1*p.g;
A(2,5) = Lambda(1,3)*B2*p.g;
A(4,3) = Lambda(2,2)*B1*p.g;
A(4,5) = Lambda(2,3)*B2*p.g;
A(6,3) = Lambda(3,2)*B1*p.g;
A(6,5) = Lambda(3,3)*B2*p.g;
B(2) = Lambda(1,1);
B(4) = Lambda(2,1);
B(6) = Lambda(3,1);

C = eye(6);
D = zeros(6,1);
end
