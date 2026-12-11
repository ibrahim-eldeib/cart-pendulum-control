function [A, B] = linearize_fd(f, z0, u0, eps_z, eps_u)
% LINEARIZE_FD  Numerically linearize zdot = f(z,u) about (z0,u0) using
%   central finite differences. Generic helper shared by both the single-
%   and double-pendulum projects (avoids needing the Symbolic Math
%   Toolbox just to get A,B for LQR design).
%
%   f    : function handle, zdot = f(z,u)
%   z0   : nx x 1 equilibrium state
%   u0   : nu x 1 equilibrium input
%   eps_z, eps_u : optional perturbation sizes (default 1e-6)

    if nargin < 4, eps_z = 1e-6; end
    if nargin < 5, eps_u = 1e-6; end

    nx = length(z0);
    nu = length(u0);

    A = zeros(nx, nx);
    for i = 1:nx
        dz = zeros(nx,1); dz(i) = eps_z;
        fp = f(z0+dz, u0);
        fm = f(z0-dz, u0);
        A(:,i) = (fp - fm) / (2*eps_z);
    end

    B = zeros(nx, nu);
    for j = 1:nu
        du = zeros(nu,1); du(j) = eps_u;
        fp = f(z0, u0+du);
        fm = f(z0, u0-du);
        B(:,j) = (fp - fm) / (2*eps_u);
    end
end
