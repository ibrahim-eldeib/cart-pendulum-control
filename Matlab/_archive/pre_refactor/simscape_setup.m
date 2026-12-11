function S = simscape_setup(arg, Ts)
% SIMSCAPE_SETUP  Design the controller for a Simscape Multibody plant, tune
% the swing-up against that plant, verify it, and print the wiring checklist.
%
%   S = simscape_setup                % the project's design plant, ideal joints
%   S = simscape_setup('ideal')       % same
%   S = simscape_setup('damped')      % project plant, joints given its friction
%   S = simscape_setup(p)             % YOUR plant, from simscape_identify
%   S = simscape_setup(p, Ts)         % ... at a given controller sample time
%
%   S is assigned into the base workspace, where the MATLAB Function block
%   holding simscape_controller.m looks for it.
%
%   WHAT IT DESIGNS
%     * the LQR balance gain, from Bryson weights on your plant
%     * a relaxed catch gain, because the fast regulator pulls more cart speed
%       than the limit allows when catching a swing-up (trial 9 measures it)
%     * the swing-up, by simulating it on your plant across a grid of energy
%       margins and re-centering gains, and keeping the setting that reaches
%       the top with the smallest cart excursion
%
%   That last one is the part worth explaining. The pump aims the pendulum at
%   an energy slightly above the upright equilibrium's, and the right amount
%   of "slightly" is whatever friction takes off it on the way up: zero on
%   ideal joints, about 0.1 J with the project's damping. The re-centering
%   gain then decides how far down the rail the cart wanders getting there --
%   a swing-up that works but runs off the end of the rail is not a swing-up.
%   Both are swept on YOUR plant at the rate you will actually run. If nothing
%   works within your speed limit, it raises the limit until something does
%   and tells you the number, which is an answer about the rig rather than a
%   failure message about the controller.
%
%   The pump gains themselves scale with the plant's mass, since they are
%   force per unit of error: on a 30 g cart the project's values would be a
%   40x stiffer velocity loop than intended.
%
%   THE EXPERIMENTS, if you would rather measure the plant than take it from
%   CAD. These need simscape_identify.m, which is in _archive/.
%
%   E1  pendulum free swing, cart held.
%       Prismatic: Actuation > Motion = Provided by Input; feed it Constant 0
%       through a Simulink-PS Converter set to provide the input and its first
%       two derivatives. Revolute: State Targets > Position = 5 deg, High.
%       Simulate 6 s, log t and the revolute angle.
%   E2  cart driven, pendulum rigid.
%       Revolute: Actuation > Motion = Provided by Input, Constant 0.
%       Prismatic: back to Force = Provided by Input, feed Constant 1 N.
%       Simulate 1 s, log t and the prismatic velocity.
%   E3  everything free.
%       Both joints: Motion = Automatically Computed. Revolute State Target
%       = 0 deg (hanging). Prismatic force = Constant 1 N. Simulate 0.5 s,
%       log t and the prismatic velocity.
%   Then:  p = simscape_identify(E1, E2, E3);  S = simscape_setup(p);

    if nargin < 1 || isempty(arg), arg = 'ideal'; end
    if nargin < 2 || isempty(Ts),  Ts  = 0.002;   end

    if ischar(arg) || (exist('isstring','builtin') && ~isstruct(arg) && ~ischar(arg))
        switch lower(char(arg))
            case 'ideal'
                p = params_single(); p.b0 = 0; p.b1 = 0;
                src = 'project design plant, ideal joints';
            case 'damped'
                p = params_single();
                src = 'project design plant, joints damped to match';
            otherwise
                error('simscape_setup: expected ''ideal'', ''damped'', or a params struct');
        end
    else
        p = arg;
        src = 'plant identified from your Simscape model';
    end

    [Alin, Blin] = linear_model_single(p, 'both');

    % A wider R grid than trial 4's: an identified plant can be much heavier
    % than the design plant, and then the Bryson point is far too aggressive
    % for the same actuator.
    [K_lqr, Qb, Rb, sweep] = nominal_design_single(p, logspace(4, -2, 13));
    R_catch = 300;
    K_catch = lqr(Alin, Blin, Qb, Rb*R_catch);
    if ~sweep(1).fits
        fprintf('\n  NOTE: even the gentlest LQR in the sweep needs %.2f N to recover\n', ...
            min([sweep.peaku]));
        fprintf('  a 5 deg tilt, against a %.1f N limit. This plant is under-actuated;\n', p.u_max);
        fprintf('  raise u_max in the params struct or lighten the CAD before going on.\n');
    end

    % ---- the struct the controller reads ---------------------------------
    S = struct();
    S.M = p.M; S.m = p.m; S.l = p.l; S.L = p.L; S.I = p.I; S.g = p.g;
    S.u_max = p.u_max; S.v_max = p.v_max; S.x_max = p.x_max;

    S.th_sign   = 1;        % +1 or -1: set from simscape_verify_plant
    S.th_offset = pi;       % your revolute zero is HANGING, the project's is UP

    S.enable_swingup = true;
    S.K     = K_catch(:)';
    S.x_ref = 0;

    % The pump gains are FORCE per unit of error, so they scale with the mass
    % they are pushing. Left unscaled, the project's kp = 40 N/(m/s) on a 30 g
    % cart is a 40x stiffer velocity loop than intended and the force is
    % saturated from end to end. The reference plant is 1.3 kg.
    sc     = (p.M + p.m)/1.3;
    S.V    = p.v_max;
    S.kp   = 40*sc;
    S.kx   = 0.5*sc;
    S.kbrk = 400*sc;
    S.dE   = 0.05*(p.m*p.g*p.l)/0.883;     % taper width, scaled to the plant

    ideal_joints = (p.b0 < 1e-6 && p.b1 < 1e-6);
    if ideal_joints
        S.gate_th = deg2rad(16); S.gate_w = 1.0;
    else
        S.gate_th = deg2rad(8);  S.gate_w = 1.5;
    end
    S.release_th = deg2rad(40);
    S.Eov = 0;

    % ---- tune the swing-up on THIS plant ---------------------------------
    %
    % Two knobs, swept together because they trade against each other: the
    % energy margin Eov decides whether the pendulum arrives at the catch
    % window at all, and the re-centering gain kx decides how far down the
    % rail the cart wanders getting it there. A swing-up that works but runs
    % off the end of the rail is not a swing-up.
    Etop  = p.m*p.g*p.l;
    egrid = Etop*[0 0.004 0.008 0.012 0.020 0.040 0.080];
    kgrid = [0.5 2 10]*sc;
    fprintf('\nTuning the swing-up on this plant (%d runs)...\n', numel(egrid)*numel(kgrid));

    best = []; best_px = inf;
    for a = 1:numel(kgrid)
        S.kx = kgrid(a);
        for b = 1:numel(egrid)
            S.Eov = egrid(b);
            [ok, t_h, pv, px] = try_swingup(S, p, Ts, 22);
            if ok && px < best_px
                best = [kgrid(a), egrid(b), t_h, pv, px]; best_px = px;
            end
        end
    end

    if ~isempty(best)
        S.kx = best(1); S.Eov = best(2);
        [~, t_h, pv, px, pu] = try_swingup(S, p, Ts, 22);
        fprintf('  WORKS: kx %.4f, energy margin %.5f J.\n', S.kx, S.Eov);
        fprintf('  hand-off %.2f s, peak |v| %.3f m/s (limit %.2f), peak |x| %.3f m', ...
            t_h, pv, p.v_max, px);
        fprintf(' (rail %.2f), peak |F| %.3f N\n', p.x_max, pu);
    else
        % Nothing works at this speed limit. The useful question is not
        % "why not" but "what would": sweep the limit upward and report the
        % first value that does, so the number is an answer about the rig
        % rather than a failure message about the controller.
        fprintf('  NO setting swings this plant up within %.2f m/s.\n', p.v_max);
        S.kx = kgrid(end); found_V = [];
        for f = [1.25 1.5 1.75 2.0 3.0]
            S.V = f*p.v_max;
            for b = 1:numel(egrid)
                S.Eov = egrid(b);
                [ok, t_h, pv, px] = try_swingup(S, p, Ts, 22);
                if ok && px < p.x_max
                    found_V = [S.V, S.Eov, t_h, pv, px]; break;
                end
            end
            if ~isempty(found_V), break; end
        end
        if ~isempty(found_V)
            fprintf('  It DOES swing up at %.2f m/s: hand-off %.2f s, peak |x| %.3f m.\n', ...
                found_V(1), found_V(3), found_V(5));
            fprintf('  So the speed limit, not the actuator, is what blocks it. Either\n');
            fprintf('  raise v_max to about %.2f m/s, or accept balance-only and start\n', found_V(1));
            fprintf('  the pendulum near upright.\n');
            fprintf('  Leaving S.V at %.2f m/s (your limit) -- raise it yourself if that\n', p.v_max);
            fprintf('  is the call you want to make.\n');
            S.V = p.v_max; S.Eov = egrid(2);
        else
            S.V = p.v_max; S.Eov = egrid(2);
            fprintf('  It does not swing up even at 3x the speed limit. Check the plant\n');
            fprintf('  parameters and the %.2f N force limit before going further.\n', p.u_max);
        end
        fprintf('  Set S.enable_swingup = false to run balance-only meanwhile.\n');
    end

    % ---- balance envelope on this plant, at this rate --------------------
    tilts = [5 10 15 20 25 30];
    env = 0;
    for tl = tilts
        if try_balance(S, p, Ts, tl), env = tl; else, break; end
    end
    fprintf('  Balance envelope at %.0f Hz: recovers up to %d deg.\n\n', 1/Ts, env);

    assignin('base', 'S', S);

    % ---- checklist --------------------------------------------------------
    fprintf('=== Simscape setup: %s ===\n\n', src);
    fprintf('S is now in the base workspace.\n');
    fprintf('  A = %.4f kg   B = %.4f kg m   C = %.4f kg m^2   b0 = %.4f   b1 = %.4f\n', ...
        p.M+p.m, p.m*p.l, p.I+p.m*p.l^2, p.b0, p.b1);
    fprintf('  balance gain K = [%s]\n', sprintf('%.3f ', S.K));
    fprintf('  pump: V %.2f m/s, kp %.0f, kx %.1f, kbrk %.0f, Eov %.4f J, gate %.0f deg\n\n', ...
        S.V, S.kp, S.kx, S.kbrk, S.Eov, rad2deg(S.gate_th));

    fprintf('1. PRISMATIC JOINT (cart)\n');
    fprintf('   Actuation > Force  : Provided by Input\n');
    fprintf('   Actuation > Motion : Automatically Computed\n');
    fprintf('   Sensing            : Position, Velocity\n');
    fprintf('   Internal Mechanics > Damping Coefficient : %.4f N/(m/s)\n', p.b0);
    fprintf('   Limits             : consider +-%.2f m, to model the real rail\n\n', p.x_max);

    fprintf('2. REVOLUTE JOINT (pendulum)\n');
    fprintf('   Actuation > Torque : None\n');
    fprintf('   Actuation > Motion : Automatically Computed\n');
    fprintf('   Sensing            : Position, Velocity\n');
    fprintf('   Internal Mechanics > Damping Coefficient : %.4f N*m/(rad/s)\n', p.b1);
    fprintf('   State Targets > Position : 1 deg, Priority High  (for a swing-up)\n');
    fprintf('        1 deg and not 0: hanging dead still is an equilibrium, and\n');
    fprintf('        the pump produces no force at all there.\n\n');

    fprintf('3. CONVERTERS -- set every unit explicitly\n');
    fprintf('   Simulink-PS on the force input : Input signal unit = N   <-- check this\n');
    fprintf('   PS-Simulink on the outputs     : m, m/s, rad, rad/s\n\n');

    fprintf('4. CONTROLLER BLOCK\n');
    fprintf('   MATLAB Function block, body = simscape_controller.m\n');
    fprintf('   Inputs  x, v, th_s, w_s   Outputs  F, mode\n');
    fprintf('   Edit Data > S > Scope: Parameter (reads S from the base workspace)\n');
    fprintf('   Block sample time: %g  (%.0f Hz)\n\n', Ts, 1/Ts);

    fprintf('5. SOLVER: variable-step ode23t or ode15s, max step %g, rel tol 1e-4.\n\n', Ts);

    fprintf('6. FIRST, run simscape_verify_plant on an open-loop log. It reports\n');
    fprintf('   the S.th_sign your model needs -- a wrong sign drives a correct\n');
    fprintf('   controller straight into the floor, and it cannot be read off\n');
    fprintf('   the model by eye.\n\n');
end

% =====================================================================
function [ok, t_h, pv, px, pu] = try_swingup(S, p, Ts, T)
% Closed-loop swing-up with the controller held at the sample rate, on the
% nonlinear plant. Same control law as the MATLAB Function block.
    nsub = max(1, round(Ts/5e-4)); h = Ts/nsub;
    z = [0; pi - deg2rad(1); 0; 0];
    latched = false; t_h = NaN; pv = 0; px = 0; pu = 0;
    for k = 1:round(T/Ts)
        [F, mo] = sim_ctrl(z, S, latched);
        if mo == 1, latched = true; end
        if latched && isnan(t_h), t_h = (k-1)*Ts; end
        for j = 1:nsub, z = rk4_step(@dynamics_single, z, F, h, p); end
        pv = max(pv, abs(z(3))); px = max(px, abs(z(1))); pu = max(pu, abs(F));
    end
    thw = mod(z(2)+pi, 2*pi) - pi;
    ok = latched && abs(thw) < deg2rad(5) && abs(z(4)) < 0.5 && ...
         pv <= 1.02*S.V && px < p.x_max;
end

function ok = try_balance(S, p, Ts, tilt_deg)
    nsub = max(1, round(Ts/5e-4)); h = Ts/nsub;
    z = [0; deg2rad(tilt_deg); 0; 0];
    for k = 1:round(8/Ts)
        F = sim_ctrl(z, S, true);
        for j = 1:nsub, z = rk4_step(@dynamics_single, z, F, h, p); end
    end
    thw = mod(z(2)+pi, 2*pi) - pi;
    ok = abs(rad2deg(thw)) < 1 && abs(z(1)) < p.x_max;
end

function [F, mode] = sim_ctrl(z, S, latched)
% The control law of simscape_controller.m, with the latch passed in rather
% than held in a persistent, so it can be simulated here.
    x = z(1); th = z(2); v = z(3); thd = z(4);
    thw = mod(th + pi, 2*pi) - pi;
    in_gate = abs(thw) < S.gate_th && abs(thd) < S.gate_w;
    mode = double(in_gate || (latched && abs(thw) <= S.release_th));
    if mode == 1 || ~S.enable_swingup
        mode = 1;
        F = -(S.K(1)*(x - S.x_ref) + S.K(2)*thw + S.K(3)*v + S.K(4)*thd);
    else
        E    = 0.5*(S.I + S.m*S.l^2)*thd^2 + S.m*S.g*S.l*cos(th);
        Etgt = S.m*S.g*S.l + S.Eov;
        if S.dE > 0, s = max(-1, min(1, (Etgt - E)/S.dE)); else, s = 1; end
        sw = sign(thd*cos(th)); if sw == 0, sw = 1; end
        F = S.kp*(-S.V*s*sw - v) - S.kx*(x - S.x_ref);
        if abs(v) > S.V, F = F - S.kbrk*(abs(v) - S.V)*sign(v); end
    end
    F = max(min(F, S.u_max), -S.u_max);
end
