function [K, A, B] = computeLQRGain(p, Q, R)
%COMPUTELQRGAIN Compute nominal LQR feedback gain u = -K*x.

[A, B, C, D] = buildLinearModel(p);
plant = ss(A, B, C, D);
K = lqr(plant, Q, R);
end
