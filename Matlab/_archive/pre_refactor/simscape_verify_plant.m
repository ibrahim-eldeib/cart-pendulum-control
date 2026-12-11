function out = simscape_verify_plant(t, x, th_s, F, p_id)
% SIMSCAPE_VERIFY_PLANT  Check a Simscape model against the model the gains
% were designed on, and report the angle convention it uses.
%
%   out = simscape_verify_plant(t, x, th_s, F)
%
%   t     time vector from the log            s
%   x     prismatic joint position            m
%   th_s  revolute joint angle, as logged     rad
%   F     the CONSTANT force you applied      N   (a scalar, e.g. 1)
%
%   THE TEST. Disconnect the controller and drive the prismatic joint with a
%   constant force instead:
%
%     Constant(1) -> Simulink-PS Converter -> prismatic force port
%
%   Start from rest with the pendulum hanging (revolute State Target 0 deg,
%   priority High, velocity 0), simulate about 1.5 s, and log t, the prismatic
%   position and the revolute angle. Then call this function.
%
%   WHAT IT TELLS YOU
%
%   1. S.th_sign. The pendulum must appear to rotate the way the project's
%      equations say it does. At theta = pi the model gives thetaddot =
%      +2.326*u, so a positive force must make theta INCREASE. Whether your
%      joint reads that as increasing or decreasing depends on which way its
%      rotation axis points, and no amount of staring at the model settles it.
%      This measures it.
%
%   2. Whether the plant is the same plant. It re-runs the identical input
%      through dynamics_single and compares, twice: once with the project's
%      friction and once frictionless. The smaller residual tells you both how
%      well the model matches AND which friction your joints actually have.
%      A residual of a few millimetres and a fraction of a degree over 1.5 s
%      means the models agree. Centimetres and tens of degrees mean a mass,
%      an inertia, a length or the gravity direction is wrong -- fix that
%      before blaming the controller.

%   FIFTH ARGUMENT. Pass the struct from simscape_identify to check your
%   IDENTIFIED model against the same log instead of the project's design
%   plant. That closes the loop on the identification: the parameters were
%   fitted from three short experiments, and this asks whether they predict a
%   fourth. Residuals of millimetres and fractions of a degree mean yes.

    p = params_single();
    t = t(:); x = x(:); th_s = th_s(:);
    use_id = (nargin >= 5) && ~isempty(p_id);
    if numel(F) ~= 1, error('simscape_verify_plant: F must be the scalar force you applied'); end
    if abs(F) < 1e-9, error('simscape_verify_plant: apply a non-zero force (1 N is plenty)'); end

    % ---- 1. the sign of the angle ---------------------------------------
    % Over the opening moments theta must move the way +F drives it.
    k = find(t >= t(1) + 0.15, 1, 'first');
    if isempty(k), k = numel(t); end
    dth = th_s(k) - th_s(1);
    th_sign = sign(dth)*sign(F);
    if th_sign == 0
        error(['simscape_verify_plant: the angle did not move. Is the revolute ' ...
               'joint torque set to None, and the force actually reaching the cart?']);
    end

    fprintf('\n=== Simscape plant check ===\n\n');
    fprintf('Applied %.2f N for %.2f s from hanging rest.\n', F, t(k)-t(1));
    fprintf('Angle moved %+.3f rad in that time.\n\n', dth);
    fprintf('1. ANGLE CONVENTION\n');
    fprintf('   set  S.th_sign   = %+d\n', th_sign);
    fprintf('   set  S.th_offset = pi     (your zero is hanging)\n\n');

    % ---- 2. does it match the model the gains came from? -----------------
    th0 = th_sign*th_s(1) + pi;
    z0  = [x(1); th0; 0; 0];
    th_ref = th_sign*th_s + pi;

    dt = min(1e-3, median(diff(t)));
    tsim = (t(1):dt:t(end))';
    if use_id
        names = {'your identified plant', 'your identified plant, friction removed'};
    else
        names = {'the project plant, with its friction', 'the project plant, frictionless'};
    end
    res = zeros(1,2); Xs = cell(1,2); Ts_ = cell(1,2);
    for c = 1:2
        if use_id, q = p_id; else, q = p; end
        if c == 2, q.b0 = 0; q.b1 = 0; end
        z = z0; Zs = zeros(numel(tsim), 4); Zs(1,:) = z';
        for i = 1:numel(tsim)-1
            z = rk4_step(@dynamics_single, z, F, dt, q);
            Zs(i+1,:) = z';
        end
        xi  = interp1(tsim, Zs(:,1), t, 'linear', NaN);
        thi = interp1(tsim, Zs(:,2), t, 'linear', NaN);
        ok  = ~isnan(xi);
        ex  = max(abs(xi(ok) - x(ok)));
        eth = max(abs(thi(ok) - th_ref(ok)));
        res(c) = ex/0.005 + eth/deg2rad(2);      % scaled: 5 mm and 2 deg count alike
        Xs{c} = ex; Ts_{c} = eth;
        fprintf('2.%d MATCH %s\n', c, names{c});
        fprintf('    max cart error  %8.4f m\n', ex);
        fprintf('    max angle error %8.3f deg\n', rad2deg(eth));
    end

    [~, best] = min(res);
    fprintf('\n   Closest match: %s.\n', names{best});
    if Xs{best} < 0.01 && Ts_{best} < deg2rad(3)
        if use_id
            fprintf('   VERDICT: your identified parameters predict this run. The\n');
            fprintf('   identification is sound -- run simscape_setup(p) and close the loop.\n\n');
        else
            fprintf('   VERDICT: the Simscape plant IS the plant these gains were\n');
            fprintf('   designed on. Run simscape_setup(''%s'') and close the loop.\n\n', ...
                pick(best == 2, 'ideal', 'damped'));
        end
    elseif use_id
        fprintf('   VERDICT: your identified parameters do NOT predict this run.\n');
        fprintf('   Re-check the three experiments -- most often the cart was not\n');
        fprintf('   truly held in E1, or the pendulum not truly frozen in E2.\n\n');
    else
        fprintf('   VERDICT: this is NOT the project''s design plant, which is\n');
        fprintf('   expected if your bodies come from CAD. Identify yours instead:\n');
        fprintf('     p = simscape_identify(E1, E2, E3);  S = simscape_setup(p);\n');
        fprintf('   (simscape_identify lives in _archive/ -- copy it back if needed)\n');
        fprintf('   If you meant them to match, check in this order:\n');
        fprintf('     * body masses -- a File Solid on Density 1000 kg/m^3 has\n');
        fprintf('       whatever mass its CAD volume implies, not %.2f and %.2f kg\n', p.M, p.m);
        fprintf('     * the STEP file units (m vs mm) -- a factor of 1000 in volume\n');
        fprintf('     * gravity magnitude %.2f and its direction\n', p.g);
        fprintf('     * the revolute joint carries NO actuation torque\n');
        fprintf('     * the Simulink-PS converter on the force input is in N\n');
        fprintf('     * the PS-Simulink converters are in m and rad, not mm or deg\n\n');
    end

    out = struct('th_sign', th_sign, 'th_offset', pi, ...
                 'err_x', Xs{best}, 'err_th', Ts_{best}, ...
                 'best', names{best}, 'matches', Xs{best} < 0.01 && Ts_{best} < deg2rad(3));
end
