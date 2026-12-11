function r = pend_sim(S, p, z0, T)
% PEND_SIM  Closed-loop simulation on the nonlinear plant, controller sampled.
%
%   r = pend_sim(S, p, z0, T)
%   r = pend_sim(S, p, 'swingup')         from hanging, 5 deg off, 15 s
%   r = pend_sim(S, p, 'balance', deg)    from a tilt of deg (default 10), 8 s
%   r = pend_sim(S, p, r)                 just (re)compute the metrics of r,
%                                         e.g. for a run logged from Simscape
%
%   The controller (pend_ctrl) runs every S.Ts seconds with its output held,
%   exactly as the MATLAB Function block does in Simulink; the plant is
%   integrated by RK4 at a quarter of that or finer. The start states match
%   the Simscape scenarios in pend_simscape('run', ...), so the two can be
%   overlaid directly.
%
%   r.t, r.Z [x th xd thd], r.U, r.M (mode)   one row per controller sample
%   r.ok           upright and settled at the end, never off the rail
%   r.t_handoff    first time balance took over (NaN if never)
%   r.peak_x, r.peak_v, r.peak_u, r.peak_v_pump, r.final_th_deg

    if isstruct(z0)
        r = metrics(z0, S, p);
        return
    end
    if ischar(z0)
        switch z0
            case 'swingup'
                % revolute state target 5 deg from hanging (pend_simscape)
                z0 = [0; p.th_sign*deg2rad(5) + p.th_offset; 0; 0];
                if nargin < 4, T = 15; end
            case 'balance'
                tilt = 10;
                if nargin >= 4, tilt = T; end
                z0 = [0; deg2rad(tilt); 0; 0];
                T = 8;
            otherwise
                error('pend_sim: scenario must be ''swingup'' or ''balance''');
        end
    end

    Ts   = S.Ts;
    nsub = max(1, ceil(Ts/5e-4));
    h    = Ts/nsub;
    n    = round(T/Ts);

    r.t = (0:n)'*Ts;
    r.Z = zeros(n+1, 4);
    r.U = zeros(n+1, 1);
    r.M = zeros(n+1, 1);

    z = z0(:);
    latched = false;
    for k = 1:n+1
        [F, mode, latched] = pend_ctrl(z, latched, S);
        r.Z(k,:) = z';
        r.U(k) = F;
        r.M(k) = mode;
        if k > n, break; end
        for j = 1:nsub
            k1 = pend_model(z,          F, p);
            k2 = pend_model(z + h/2*k1, F, p);
            k3 = pend_model(z + h/2*k2, F, p);
            k4 = pend_model(z + h*k3,   F, p);
            z = z + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
    end
    r = metrics(r, S, p);
end

% =====================================================================
function r = metrics(r, S, p)
    thw = mod(r.Z(:,2) + pi, 2*pi) - pi;
    last = r.t >= r.t(end) - 1;                  % the final second

    kh = find(r.M > 0.5, 1, 'first');
    if isempty(kh)
        r.t_handoff = NaN;  kh = numel(r.t);
    else
        r.t_handoff = r.t(kh);
    end

    r.peak_x      = max(abs(r.Z(:,1)));
    r.peak_v      = max(abs(r.Z(:,3)));
    r.peak_v_pump = max(abs(r.Z(1:kh,3)));
    r.peak_u      = max(abs(r.U));
    r.final_th_deg = rad2deg(thw(end));
    r.ok = all(r.M(last) > 0.5) && max(abs(thw(last))) < deg2rad(3) && ...
           max(abs(r.Z(last,4))) < 0.5 && r.peak_x < p.x_max;
end
