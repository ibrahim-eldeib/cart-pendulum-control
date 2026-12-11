function [u, mode] = swingup_controller_single(z, p, K)
% SWINGUP_CONTROLLER_SINGLE  Classical Astrom-Furuta energy-shaping swing-up.
%
%   [u, mode] = swingup_controller_single(z, p, K)
%
%   z = [x; th; xdot; thdot]   (th = 0 upright, th = pi hanging)
%   p = params_single() struct, optionally with the overrides
%         p.kx     cart re-centering gain          (default 6.0)
%         p.kv     cart damping gain               (default 1.0)
%         p.v_lim  extra braking above this speed  (default: none)
%   K = balance gain used once the pendulum enters the hand-off window
%
%   mode = 0 while pumping, 1 once the linear catch has taken over.
%
%   THE LAW. Differentiating the pendulum's energy along the true dynamics,
%
%       dE/dt = -l m cos(th) thdot xddot ,
%
%   so to raise E we want xddot opposite in sign to thdot*cos(th). With force
%   roughly proportional to cart acceleration that gives the bang-bang law
%
%       u = -u_max sign(thdot cos th) sign(E_top - E) - kx x - kv xdot
%
%   The sign(E_top - E) factor makes the pump reverse once the pendulum has
%   MORE than the energy of the upright equilibrium, so it converges to the
%   homoclinic orbit instead of spinning faster and faster.
%
%   This is the baseline of trial 9. It swings up reliably but takes the cart
%   well past 1 m/s, because the force sign holds for a whole half-swing and
%   the speed simply accumulates. swingup_pump.m is the fix.

    x = z(1); th = z(2); xd = z(3); thd = z(4);
    th_w = mod(th + pi, 2*pi) - pi;          % wrapped to (-pi, pi]

    kx = 6.0; kv = 1.0;
    if isfield(p, 'kx'), kx = p.kx; end
    if isfield(p, 'kv'), kv = p.kv; end

    gate   = deg2rad(8);                     % same hand-off window as the pump
    gate_w = 1.5;

    if abs(th_w) < gate && abs(thd) < gate_w
        mode = 1;
        u = -K*[x; th_w; xd; thd];
    else
        mode = 0;
        E    = 0.5*(p.I + p.m*p.l^2)*thd^2 + p.m*p.g*p.l*cos(th);
        Etop = p.m*p.g*p.l;                  % energy of the upright rest state

        s = sign(thd*cos(th)); if s == 0, s = 1; end
        e = sign(Etop - E);    if e == 0, e = 1; end

        u = -p.u_max*s*e - kx*x - kv*xd;

        if isfield(p, 'v_lim') && abs(xd) > p.v_lim
            u = u - 200*(abs(xd) - p.v_lim)*sign(xd);
        end
    end

    u = max(min(u, p.u_max), -p.u_max);
end
