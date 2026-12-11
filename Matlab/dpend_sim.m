function r = dpend_sim(S, p, tilt, varargin)
% DPEND_SIM  Closed-loop balance run of the double pendulum, nonlinear plant.
%
%   r = dpend_sim(S, p, tilt)
%   r = dpend_sim(S, p, tilt, 'name', value, ...)
%   r = dpend_sim(S, p, r)          just (re)compute the metrics of a run,
%                                   e.g. one logged from Simscape
%
%   tilt   initial angles from upright in degrees: [th1 th2], or one number
%          for both links leaning together (the rod "as one piece")
%
%   Options
%     'T'        run length, s                                   (6)
%     'noise'    encoder noise on [x th1 th2]: 0.2 mm, 0.05 deg  (false)
%     'push'     impulse on the cart at t = 'push_t', N s        (0)
%     'push_t'   time of the push, s                             (2)
%
%   As pend_sim: dpend_ctrl runs every S.Ts with its force held, the plant
%   is integrated by RK4 at a quarter of that or finer. With S.observer the
%   controller sees only [x th1 th2] (plus noise, if asked).
%
%   r.t, r.Z [x th1 th2 xd th1d th2d], r.U, r.Zh (estimate)
%   r.ok         both links within 1 deg of upright over the last second,
%                never off the rail
%   r.peak_x, r.peak_u, r.rms_u, r.t_settle (both links inside 1 deg after)

    if isstruct(tilt)
        r = metrics(tilt, p);
        return
    end
    opt = struct('T', 6, 'noise', false, 'push', 0, 'push_t', 2);
    for i = 1:2:numel(varargin)
        opt.(lower(varargin{i})) = varargin{i+1};
    end
    if isscalar(tilt), tilt = [tilt tilt]; end

    Ts   = S.Ts;
    nsub = max(1, ceil(Ts/5e-4));  h = Ts/nsub;
    n    = round(opt.T/Ts);
    sig  = [2e-4; deg2rad(0.05); deg2rad(0.05)];
    if opt.noise, rng(1); end

    r.t = (0:n)'*Ts;  r.Z = zeros(n+1, 6);  r.Zh = zeros(n+1, 6);  r.U = zeros(n+1, 1);
    z  = [0; deg2rad(tilt(:)); 0; 0; 0];
    xp = [z(1:3); 0; 0; 0];                      % filter seeded from the encoders
    kpush = round(opt.push_t/Ts) + 1;

    for k = 1:n+1
        if S.observer
            y = z(1:3) + opt.noise*sig.*randn(3, 1);
        else
            y = z;
        end
        [F, xp_next] = dpend_ctrl(y, xp, S);
        r.Z(k,:) = z';  r.U(k) = F;
        if S.observer, r.Zh(k,:) = (xp + S.M*(y - S.Cy*xp))'; else, r.Zh(k,:) = z'; end
        xp = xp_next;
        if k > n, break; end
        Fk = F + (k == kpush)*opt.push/Ts;      % an impulse = one held sample
        for j = 1:nsub
            k1 = dpend_model(z,          Fk, p);
            k2 = dpend_model(z + h/2*k1, Fk, p);
            k3 = dpend_model(z + h/2*k2, Fk, p);
            k4 = dpend_model(z + h*k3,   Fk, p);
            z  = z + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
    end
    r = metrics(r, p);
end

% =====================================================================
function r = metrics(r, p)
    th = mod(r.Z(:,2:3) + pi, 2*pi) - pi;
    last = r.t >= r.t(end) - 1;
    out = any(abs(th) > deg2rad(1), 2);
    k = find(out, 1, 'last');
    if isempty(k), r.t_settle = 0; elseif k == numel(r.t), r.t_settle = NaN;
    else, r.t_settle = r.t(k + 1); end
    r.peak_x = max(abs(r.Z(:,1)));
    r.peak_u = max(abs(r.U));
    r.rms_u  = sqrt(mean(r.U.^2));
    r.peak_th_deg = rad2deg(max(abs(th), [], 1));
    r.ok = all(all(abs(th(last,:)) < deg2rad(1))) && r.peak_x < p.x_max;
end
