function znext = rk4_step(f, z, u, dt, p)
% RK4_STEP  One fixed-step classical Runge-Kutta step.
%
%   f  : dynamics handle, called as f(z, u, p)
%   z  : state
%   u  : input, held constant across the step
%   dt : step size
%   p  : parameter struct passed through to f
%
%   Example:
%       z = rk4_step(@dynamics_single, z, u, 0.01, p);

    k1 = f(z,            u, p);
    k2 = f(z + dt/2*k1,  u, p);
    k3 = f(z + dt/2*k2,  u, p);
    k4 = f(z + dt*k3,    u, p);
    znext = z + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
