function S = dpend_design(p, Ts, observer)
% DPEND_DESIGN  Linear analysis and balance design for the double pendulum.
%
%   S = dpend_design(p)                 p from dpend_params or
%                                       dpend_simscape('identify')
%   S = dpend_design(p, Ts)             sample time, default 0.002 s
%   S = dpend_design(p, Ts, observer)   1 (default): Kalman filter on the
%                                       encoders [x th1 th2]; 0: full state
%
%   S is everything dpend_ctrl reads, and what the MATLAB Function block in
%   DoublePendulum.slx gets as its parameter. The steps follow the single
%   pendulum's study, on the six-state plant:
%
%   1. STRUCTURE. Open-loop poles, controllability (rank and conditioning),
%      observability for three sensor sets, transmission zeros u -> x.
%   2. LQR. Discrete (lqr_discrete = lqrd, at the block's rate) with Bryson
%      weights; the force weight is scaled by rho, and rho is chosen as in
%      pend_design: the gentlest value that still reaches the largest
%      recoverable tilt, since a stiffer gain cannot beat the force limit.
%   3. KALMAN FILTER. Steady-state, process noise as a force on the cart,
%      sensor noise of a 0.05 deg encoder and a 0.2 mm cart sensor.
%   4. CHECKS. Recovery envelope (full state and with the filter), noise,
%      a push on the cart, and robustness to plant error.

    if nargin < 2 || isempty(Ts), Ts = 0.002; end
    if nargin < 3 || isempty(observer), observer = 1; end
    tic;

    [A, B] = dpend_linearise(p);
    n = 6;

    % ---- the struct dpend_ctrl reads ---------------------------------
    S.Ts = Ts; S.u_max = p.u_max; S.x_max = p.x_max; S.x_ref = 0;
    S.th_sign = p.th_sign; S.th_offset = p.th_offset; S.th2_sign = p.th2_sign;
    S.observer = observer;
    S.Cy = [eye(3), zeros(3)];

    fprintf('\n=== Double pendulum: design (Ts = %g s, %.0f Hz) ===\n', Ts, 1/Ts);
    fprintf('  plant  A %.5f  B1 %.6f  B2 %.6f  C1 %.4e  C2 %.4e  D %.4e\n', ...
        p.A, p.B1, p.B2, p.C1, p.C2, p.D);

    % ---- 1. structure ------------------------------------------------
    S.ol_poles = sort(eig(A), 'descend');
    Co = ctrb(A, B);
    S.ctrb_rank = rank(Co);  S.ctrb_cond = cond(Co);
    sensors = {[1 2 3], 'x, th1, th2'; [2 3], 'th1, th2'; 1, 'x'; 2, 'th1'};
    S.obsv_rank = zeros(1, size(sensors, 1));
    for i = 1:size(sensors, 1)
        C = eye(n); C = C(sensors{i,1}, :);
        S.obsv_rank(i) = rank(obsv(A, C));
    end
    S.zeros_x = tzeros(A, B, [1 0 0 0 0 0]);
    fprintf('  open-loop poles %s rad/s\n', sprintf('%+.3f ', real(S.ol_poles)));
    fprintf('  controllability rank %d of 6 (condition number %.2g)\n', S.ctrb_rank, S.ctrb_cond);
    for i = 1:size(sensors, 1)
        fprintf('  observability with y = [%s]: rank %d\n', sensors{i,2}, S.obsv_rank(i));
    end
    fprintf('  zeros u -> x %s\n', sprintf('%+.3f ', S.zeros_x));

    % ---- 2. LQR ------------------------------------------------------
    S.Q  = diag(1./[0.30, deg2rad(3), deg2rad(3), 0.80, 1.5, 1.5].^2);
    S.R0 = 1/p.u_max^2;
    [S.Ad, S.Bd] = c2d_zoh(A, B, Ts);
    S.M = zeros(n, 3);

    rgrid = [0.3 1 3 10 30 100 300];
    env = zeros(size(rgrid));
    Sf = S; Sf.observer = 0;
    for i = 1:numel(rgrid)
        Sf.K = lqr_discrete(A, B, S.Q, S.R0*rgrid(i), Ts);
        env(i) = envelope(Sf, p);
    end
    i = find(env >= max(env), 1, 'last');
    S.rho = rgrid(i);  S.rho_grid = rgrid;  S.env_grid = env;
    S.K = lqr_discrete(A, B, S.Q, S.R0*S.rho, Ts);
    cl = log(eig(S.Ad - S.Bd*S.K))/Ts;            % equivalent s-plane poles
    S.cl_poles = cl;
    fprintf('  LQR (Bryson weights, rho %g): K = [%s]\n', S.rho, sprintf('%.3f ', S.K));
    fprintf('     closed-loop poles %s\n', sprintf('%.2f%+.2fi  ', [real(cl) imag(cl)]'));
    fprintf('     envelope vs rho: %s (deg, both links leaning, to 0.25 deg)\n', ...
        sprintf('%g:%.1f  ', [rgrid; env]));

    % ---- 3. Kalman filter ----------------------------------------------
    S.sig_w = 0.05;                                % N, force-like process noise
    S.sig_v = [2e-4, deg2rad(0.05), deg2rad(0.05)];
    Gw = S.Bd;                                     % noise enters like the force
    [~, P] = dlqr(S.Ad', S.Cy', Gw*S.sig_w^2*Gw' + 1e-12*eye(n), diag(S.sig_v.^2));
    S.M = P*S.Cy'/(S.Cy*P*S.Cy' + diag(S.sig_v.^2));   % current-estimator gain
    S.est_poles = log(eig((eye(n) - S.M*S.Cy)*S.Ad))/Ts;
    fprintf('  Kalman filter poles %s\n', sprintf('%.1f%+.1fi  ', ...
        [real(S.est_poles) imag(S.est_poles)]'));

    % ---- 4. checks ---------------------------------------------------
    Sf = S; Sf.observer = 0;   So = S; So.observer = 1;
    S.env_state = envelope(Sf, p);
    S.env_kf    = envelope(So, p);
    S.env_top   = envelope(Sf, p, 'top');
    rn = dpend_sim(So, p, 2, 'noise', true);
    rp = dpend_sim(S, p, 0, 'push', 0.02, 'T', 6);
    S.push_ok = rp.ok;
    fprintf('  recovers (both links leaning) up to %.1f deg with the full state, %.1f deg with the filter\n', ...
        S.env_state, S.env_kf);
    fprintf('  recovers (top link alone) up to %.1f deg\n', S.env_top);
    fprintf('  with encoder noise, from 2 deg: %s, RMS force %.3f N\n', iff(rn.ok, 'OK', 'FAILED'), rn.rms_u);
    fprintf('  push of 0.02 N s on the cart: %s, peak travel %.3f m\n', iff(rp.ok, 'OK', 'FAILED'), rp.peak_x);

    S.robust = robustness(S, p);
    fprintf('  balance from 2 deg still works with the cart and link masses each off by +-%d %%\n', S.robust);
    fprintf('  (%.1f s)\n\n', toc);
end

% =====================================================================
function [Ad, Bd] = c2d_zoh(A, B, Ts)
    n = size(A, 1); m = size(B, 2);
    F = expm([A B; zeros(m, n + m)]*Ts);
    Ad = F(1:n, 1:n); Bd = F(1:n, n+1:end);
end

function z = tzeros(A, B, C)
% Transmission zeros of a SISO (A, B, C, 0): generalised eigenvalues of the
% Rosenbrock matrix (finite ones only).
    n = size(A, 1);
    z = eig([A B; C 0], blkdiag(eye(n), 0));
    z = sort(real(z(isfinite(z))));
end

function env = envelope(S, p, mode)
% Largest initial tilt recovered from rest, to 0.25 deg, by bisection
% (recovery is monotone in the tilt: if a lean is caught, a smaller one is).
    if nargin < 3, mode = 'both'; end
    ok = @(t) dpend_sim(S, p, tilt_of(t, mode), 'T', 5).ok;
    lo = 0; hi = 16;
    if ok(hi), env = hi; return; end
    while hi - lo > 0.25
        mid = (lo + hi)/2;
        if ok(mid), lo = mid; else, hi = mid; end
    end
    env = lo;
end

function tt = tilt_of(t, mode)
    if strcmp(mode, 'both'), tt = [t t]; else, tt = [0 t]; end
end

function e_ok = robustness(S, p)
% How far the real plant may differ from the design's and balance from
% 2 deg still works, split as in pend_design: the cart mass (A) and the
% links' mass (B1, B2, C1, C2, D together: heavier or lighter links of the
% same shape), each +-e %, in every sign combination. (The six groups are
% not independent physically, so they are not perturbed one by one.)
    e_ok = 0;
    for e = [5 10 20 30 50]
        ok = true;
        for sA = [-1 1]
            for sm = [-1 1]
                q = p; q.A = p.A*(1 + sA*e/100); f = 1 + sm*e/100;
                q.B1 = p.B1*f; q.B2 = p.B2*f; q.C1 = p.C1*f; q.C2 = p.C2*f; q.D = p.D*f;
                Mq = [q.A q.B1 q.B2; q.B1 q.C1 q.D; q.B2 q.D q.C2];
                ok = ok && all(eig(Mq) > 0) && dpend_sim(S, q, 2, 'T', 5).ok;
            end
        end
        if ~ok, break; end
        e_ok = e;
    end
end

function out = iff(c, a, b)
    if c, out = a; else, out = b; end
end
