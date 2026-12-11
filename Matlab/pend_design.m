function S = pend_design(p, Ts)
% PEND_DESIGN  Design the balance gain, tune the swing-up, check both.
%
%   S = pend_design(p)        p from pend_params or pend_simscape('identify')
%   S = pend_design(p, Ts)    controller sample time, default 0.002 s
%
%   S is everything pend_ctrl reads, and what the MATLAB Function block in
%   Pendulum.slx gets as its parameter.
%
%   BALANCE. Discrete LQR (lqrd, at the rate the block runs) on the model
%   linearised about upright, with Bryson weights: each state weighted by
%   1/(largest acceptable value)^2, the force by 1/u_max^2. The weight on the
%   force is then scaled by rho, and rho is chosen, not guessed: the
%   gentlest value that still recovers from the largest tilt the force limit
%   allows, and whose catch at the end of the swing-up stays inside the speed
%   and travel limits.
%
%   SWING-UP. The pump gains are force per unit of error, so they scale with
%   the moving mass A (reference: 40 N/(m/s) on a 1.3 kg cart). The pump
%   speed V, re-centering gain kx, taper width dE and energy margin Eov (how
%   far above the upright energy to aim, to cover what friction takes on
%   the way up) are swept on this plant at this sample rate; the setting kept
%   is the middle of the widest band of margins that works.
%
%   Everything is simulated with pend_sim, i.e. with the exact control law
%   that runs in Simulink.

    if nargin < 2 || isempty(Ts), Ts = 0.002; end
    tic;

    % ---- linearisation about upright (exact, from pend_model's equations) --
    [Alin, Blin] = linearise(p);

    % ---- the struct pend_ctrl reads -------------------------------------
    S.A = p.A; S.B = p.B; S.C = p.C; S.g = p.g;
    S.u_max = p.u_max; S.v_max = p.v_max; S.x_max = p.x_max;
    S.Ts = Ts;
    S.th_sign = p.th_sign; S.th_offset = p.th_offset;
    S.swingup = 1;
    S.x_ref = 0;

    sc   = p.A/1.3;                      % pump gains scale with moving mass
    Etop = p.g*p.B;                      % pendulum energy at upright
    S.V    = 0.5*p.v_max;
    S.kp   = 40*sc;
    S.kx   = 2*sc;
    S.kbrk = 400*sc;
    S.dE   = 0.057*Etop;
    S.Eov  = 0.1*Etop;
    S.a_brake  = 0.5*p.u_max/p.A;        % rail guard: brake at half the
    S.x_margin = 0.03;                   % actuator's authority, stop 3 cm short
    S.gate_th = deg2rad(12);
    S.gate_w  = 3.0;
    S.release_th = deg2rad(40);

    Q  = diag(1./[0.30, deg2rad(6), 0.80, 1.50].^2);   % x, th, xd, thd
    R0 = 1/p.u_max^2;
    S.K = lqrd(Alin, Blin, Q, R0, Ts);

    fprintf('\n=== Controller design (Ts = %g s, %.0f Hz) ===\n', Ts, 1/Ts);
    fprintf('  plant  A %.5f kg   B %.6f kg m   C %.4e kg m^2   b0 %g   b1 %g\n', ...
        p.A, p.B, p.C, p.b0, p.b1);
    fprintf('  limits u %.2f N   x %.2f m   v %.2f m/s\n', p.u_max, p.x_max, p.v_max);
    fprintf('  open-loop unstable pole %+.2f rad/s\n', max(real(eig(Alin))));

    % ---- 1. the swing-up, with a moderate balance gain -------------------
    % For each pump speed V, re-centering kx and taper width dE, sweep the
    % energy margin Eov and find the widest unbroken band of margins that
    % work. Take the widest band (ties: least rail used) and its middle. A
    % wide band is what survives friction and plant error the design did not
    % see; the edge of a narrow one is a coin toss.
    S.K = lqrd(Alin, Blin, Q, R0*300, Ts);
    egrid = Etop*[0 0.02 0.04 0.06 0.08 0.10 0.13 0.16 0.20];
    best = [0 inf];  S0 = S;
    for V = p.v_max*[0.3 0.4 0.5 0.6 0.7]
        for kx = sc*[0.5 2]
            for dE = Etop*[0.057 0.15]
                okv = false(size(egrid)); px = zeros(size(egrid));
                for b = 1:numel(egrid)
                    Si = S0; Si.V = V; Si.kx = kx; Si.dE = dE; Si.Eov = egrid(b);
                    r = pend_sim(Si, p, 'swingup');
                    okv(b) = good(r, Si); px(b) = r.peak_x;
                end
                [i0, i1] = widest_run(okv);
                if isempty(i0), continue; end
                w = i1 - i0 + 1; pxw = max(px(i0:i1));
                if w > best(1) || (w == best(1) && pxw < best(2))
                    best = [w pxw];
                    S = S0; S.V = V; S.kx = kx; S.dE = dE;
                    S.Eov = egrid(floor((i0 + i1)/2));
                    S.Eov_band = egrid([i0 i1]);
                end
            end
        end
    end
    best = best(2);
    if ~isfinite(best)
        warning('pend_design:swingup', ['No pump setting swings this plant up inside ' ...
            'the limits. Raise v_max or x_max, or set S.swingup = 0 for balance only.']);
    end

    % Middle of the band by value, not by grid index: the margin has to
    % cover an error in the energy estimate either way.
    if isfield(S, 'Eov_band')
        Si = S; Si.Eov = mean(S.Eov_band);
        if good(pend_sim(Si, p, 'swingup'), Si), S = Si; end
    end

    % ---- 2. the balance gain: the gentlest that recovers the most --------
    % A faster gain buys nothing once the force limit, not the gain, sets
    % how far the pendulum can lean and still be caught; it only amplifies
    % sensor noise. So take the largest rho that still reaches the best
    % recovery envelope, and whose catch at the end of the swing-up fits.
    rgrid = [1 3 10 30 100 300 1000];
    env = zeros(size(rgrid)); fits = false(size(rgrid));
    for i = 1:numel(rgrid)
        Si = S; Si.K = lqrd(Alin, Blin, Q, R0*rgrid(i), Ts);
        env(i)  = balance_envelope(Si, p);
        fits(i) = ~isfinite(best) || good(pend_sim(Si, p, 'swingup'), Si);
    end
    i = find(fits & env >= max(env(fits)), 1, 'last');
    if isempty(i), i = find(rgrid == 300); end
    S.rho = rgrid(i);
    S.K = lqrd(Alin, Blin, Q, R0*S.rho, Ts);

    % ---- report ------------------------------------------------------------
    r   = pend_sim(S, p, 'swingup');
    env = balance_envelope(S, p);
    cl  = eig(Alin - Blin*S.K);
    fprintf('  balance  K = [%s]   (rho %g)\n', sprintf('%.4f ', S.K), S.rho);
    fprintf('           closed-loop poles %s\n', sprintf('%.2f%+.2fi  ', [real(cl) imag(cl)]'));
    fprintf('           recovers from tilts up to %d deg (force-limited)\n', env);
    fprintf('  swing-up V %.2f m/s  kp %.3f  kx %.3f  kbrk %.2f  dE %.2e J\n', ...
        S.V, S.kp, S.kx, S.kbrk, S.dE);
    if isfield(S, 'Eov_band')
        fprintf('           energy margin %.3f of upright (works from %.3f to %.3f)\n', ...
            S.Eov/Etop, S.Eov_band(1)/Etop, S.Eov_band(2)/Etop);
    end
    fprintf('           hand-off %.2f s   peak |x| %.3f m   peak |v| %.3f m/s   peak |F| %.3f N   %s\n', ...
        r.t_handoff, r.peak_x, r.peak_v, r.peak_u, iff(r.ok, 'OK', 'FAILED'));
    [rm, rl] = robustness(S, p);
    fprintf('  robustness: the whole swing-up + catch still works with\n');
    fprintf('     the masses off by +-%d %%  (A, and B with C, in every sign combination)\n', rm);
    fprintf('     the equivalent length C/B off by +-%d %%\n', rl);
    fprintf('  (%.1f s)\n\n', toc);
end

% =====================================================================
function [Alin, Blin] = linearise(p)
% pend_model about z = 0, u = 0, in closed form.
    d = p.A*p.C - p.B^2;
    Alin = [0 0 1 0;
            0 0 0 1;
            0, -p.g*p.B^2/d, -p.C*p.b0/d,  p.B*p.b1/d;
            0,  p.A*p.g*p.B/d, p.B*p.b0/d, -p.A*p.b1/d];
    Blin = [0; 0; p.C/d; -p.B/d];
end

function ok = good(r, S)
% Up and settled, on the rail, and the cart speed held to its limit (2 %
% allowance for the tracking transient at each flip of the pump).
    ok = r.ok && r.peak_v <= 1.02*S.v_max;
end

function [i0, i1] = widest_run(ok)
% First and last index of the longest run of true in ok ([] if none).
    i0 = []; i1 = []; n = 0; k = 1;
    while k <= numel(ok)
        if ok(k)
            j = k;
            while j < numel(ok) && ok(j+1), j = j + 1; end
            if j - k + 1 > n, n = j - k + 1; i0 = k; i1 = j; end
            k = j + 1;
        else
            k = k + 1;
        end
    end
end

function env = balance_envelope(S, p)
% Largest tilt (5 deg steps) the balance controller recovers from at rest.
    env = 0;
    Sb = S; Sb.swingup = 0;
    for tilt = 5:5:40
        r = pend_sim(Sb, p, 'balance', tilt);
        if r.ok, env = tilt; else, break; end
    end
end

function [pm, pl] = robustness(S, p)
% How far the real plant may differ from the design's and the swing-up plus
% catch still work, split the way the physics splits it:
%   pm  mass error: A, and B with C together (a heavier or lighter rod of the
%       same shape), in every sign combination
%   pl  length error: C/B alone, the equivalent pendulum length. The energy
%       the pump steers by depends on it, so it matters most -- and it is the
%       easiest to know: the free-swing period fixes it.
    pm = 0;
    for e = [5 10 20 30]
        ok = true;
        for sA = [-1 1]
            for sm = [-1 1]
                q = p; q.A = p.A*(1+sA*e/100);
                q.B = p.B*(1+sm*e/100); q.C = p.C*(1+sm*e/100);
                ok = ok && q.A*q.C > q.B^2 && survives(S, q);
            end
        end
        if ~ok, break; end
        pm = e;
    end
    pl = 0;
    for e = [1 2 3 5 8 10]
        ok = true;
        for s = [-1 1]
            q = p; q.C = p.C*(1+s*e/100);
            ok = ok && q.A*q.C > q.B^2 && survives(S, q);
        end
        if ~ok, break; end
        pl = e;
    end
end

function ok = survives(S, q)
    r = pend_sim(S, q, 'swingup');
    ok = r.ok && r.peak_v <= 1.1*S.v_max;
end

function out = iff(c, a, b)
    if c, out = a; else, out = b; end
end
