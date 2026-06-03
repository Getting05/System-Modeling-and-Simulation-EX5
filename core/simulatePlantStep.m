function Xnext = simulatePlantStep(X, force, dt, p)
%SIMULATEPLANTSTEP Fourth-order Runge-Kutta integration for the nonlinear plant.

f = @(state) doubleCartPoleDynamics(state, force, p);
k1 = f(X);
k2 = f(X + 0.5*dt*k1);
k3 = f(X + 0.5*dt*k2);
k4 = f(X + dt*k3);
Xnext = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);

% Keep angular values numerically bounded without changing physical state.
Xnext(3) = atan2(sin(Xnext(3)), cos(Xnext(3)));
Xnext(5) = atan2(sin(Xnext(5)), cos(Xnext(5)));
end
