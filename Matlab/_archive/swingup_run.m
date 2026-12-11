function [ok, t_handoff, peak_v_pump, peak_v_catch, peak_x, peak_u, t, Z, U, M] = ...
        swingup_run(z0, dt, T, p, ctrl)
% SWINGUP_RUN  Simulate a swing-up manoeuvre and report what it cost.
%
%   [ok, t_handoff, peak_v_pump, peak_v_catch, peak_x, peak_u, t, Z, U, M] = ...
%       swingup_run(z0, dt, T, p, ctrl)
%
%   ctrl is a handle taking the state and returning [u, mode], where mode = 1
%   means the linear balance controller has taken over. Integration is RK4 on
%   the full nonlinear plant -- no small-angle approximation anywhere.
%
%   The cart-speed peak is reported SEPARATELY for the two phases, because they
%   are limited by different things: the pump phase by the velocity reference,
%   the catch phase by the balance gain. Trial 9 needs both to see which of the
%   two is the binding constraint.
%
%   ok is true only if the pendulum is genuinely up and settled at the end of
%   the run, not merely if it passed through the hand-off window once.

    n = round(T/dt);
    t = (0:n)'*dt;
    Z = zeros(n+1, 4);  Z(1,:) = z0(:)';
    U = zeros(n, 1);
    M = zeros(n, 1);

    z = z0(:);
    latched = false;
    t_handoff = NaN;
    k_handoff = n;

    for k = 1:n
        [u, mode] = ctrl(z);
        if mode == 1 && ~latched
            latched = true;
            t_handoff = t(k);
            k_handoff = k;
        end
        if latched, mode = 1; end          % report the phase, not the instant
        U(k) = u;  M(k) = mode;

        z = rk4_step(@dynamics_single, z, u, dt, p);
        Z(k+1,:) = z';
    end

    th_end  = mod(Z(end,2) + pi, 2*pi) - pi;
    thd_end = Z(end,4);
    ok = latched && abs(th_end) < deg2rad(5) && abs(thd_end) < 0.5;

    v = Z(:,3);
    peak_v_pump  = max(abs(v(1:k_handoff)));
    if latched && k_handoff < n
        peak_v_catch = max(abs(v(k_handoff+1:end)));
    else
        peak_v_catch = 0;
    end
    peak_x = max(abs(Z(:,1)));
    peak_u = max(abs(U));
end
