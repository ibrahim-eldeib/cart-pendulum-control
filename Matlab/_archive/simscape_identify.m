function p = simscape_identify(E1, E2, E3, g)
% SIMSCAPE_IDENTIFY  Measure a Simscape model's plant parameters from three
% short open-loop experiments, and return them as a parameter struct.
%
%   p = simscape_identify(E1, E2, E3)
%   p = simscape_identify(E1, E2, E3, g)      % g defaults to 9.80665
%
%   Each argument is a struct of logged signals. Every field is a column
%   vector of the same length except the scalar force.
%
%     E1  pendulum free swing, CART HELD STILL
%         E1.t   time                 s
%         E1.th  revolute angle       rad   (raw, as your joint reports it)
%
%     E2  cart driven, PENDULUM HELD RIGID
%         E2.t   time                 s
%         E2.v   prismatic velocity   m/s
%         E2.F   the constant force applied (scalar)   N
%
%     E3  everything free, constant force from HANGING REST
%         E3.t   time                 s
%         E3.v   prismatic velocity   m/s
%         E3.F   the constant force applied (scalar)   N
%
%   WHY THREE. The dynamics depend on exactly three inertial groups (see
%   params_from_model): A = M+m, B = m*l, C = I+m*l^2. Each experiment is
%   chosen to isolate one combination so that nothing has to be fitted blind:
%
%     E1 -> B/C  and  b1/C     the free-swing frequency is w_n^2 = g*B/C, and
%                              its decay rate is b1/(2C)
%     E2 -> A    and  b0       with the pendulum rigid the cart is a mass and
%                              a damper: A*vdot + b0*v = F
%     E3 -> C                  from the initial cart acceleration with the
%                              pendulum free, C F/(AC - B^2)
%
%   Together those give all five. Nothing here depends on the CAD being right,
%   which is the point: it measures the plant you actually built, including a
%   wrong density, a STEP file read in millimetres, or a joint axis pointing
%   somewhere unintended.
%
%   HOW TO RUN THE EXPERIMENTS -- see the header of simscape_setup.m for the
%   block-by-block version. In outline:
%     E1  prismatic Actuation > Motion = Provided by Input, feed Constant 0
%         (that pins the cart); revolute State Target = 5 deg; simulate 6 s.
%     E2  revolute Actuation > Motion = Provided by Input, feed Constant 0
%         (that freezes the pendulum); prismatic force = Constant 1 N; 1 s.
%     E3  both joints back to Automatically Computed; revolute State Target
%         = 0 deg (hanging); prismatic force = Constant 1 N; 0.5 s.

    if nargin < 4 || isempty(g), g = 9.80665; end

    % ---- E1: free swing -> B/C and b1/C ---------------------------------
    % The period and decay live in swing_period.m, so the CAD route
    % (verify_swing_period) measures them exactly the same way.
    [T_full, sigma, w_n] = swing_period(E1.t, E1.th);
    T_half = T_full/2;
    k_BC  = w_n^2/g;                          % = B/C
    b1_C  = 2*sigma;                          % = b1/C

    % ---- E2: cart alone -> A and b0 --------------------------------------
    t2 = E2.t(:); v2 = E2.v(:); F2 = E2.F;
    if numel(F2) ~= 1 || abs(F2) < 1e-9
        error('simscape_identify: E2.F must be the non-zero constant force you applied');
    end
    vd = gradient(v2, t2);
    % vdot = F/A - (b0/A) v   ->   regress vdot on [1, v]
    R  = [ones(numel(v2),1), v2] \ vd;
    A  = F2/R(1);
    b0 = -R(2)*A;
    if A <= 0
        error(['simscape_identify: E2 gives a negative total mass. Is the force ' ...
               'sign right, and is the pendulum actually frozen?']);
    end
    b0 = max(b0, 0);

    % ---- E3: pendulum free -> C ------------------------------------------
    t3 = E3.t(:); v3 = E3.v(:); F3 = E3.F;
    if numel(F3) ~= 1 || abs(F3) < 1e-9
        error('simscape_identify: E3.F must be the non-zero constant force you applied');
    end
    % initial cart acceleration, from a straight-line fit over the opening
    % moments (before the pendulum has swung far enough to matter)
    kend = find(t3 <= t3(1) + 0.08, 1, 'last');
    if isempty(kend) || kend < 3, kend = min(numel(t3), 10); end
    W  = [t3(1:kend), ones(kend,1)] \ v3(1:kend);
    a0 = W(1);
    if abs(a0) < 1e-9
        error('simscape_identify: E3 shows no cart acceleration. Is the force reaching the joint?');
    end
    C0 = (A - F3/a0)/k_BC^2;
    if C0 <= 0
        error(['simscape_identify: E3 gives a non-physical pendulum inertia (%.4g). ' ...
               'Check that BOTH joints are back to Automatically Computed and that ' ...
               'the pendulum starts hanging, not upright.'], C0);
    end

    % That estimate is a good starting point but a poor final answer: it leans
    % on a single slope, and C enters as A - F/a0, a difference of two similar
    % numbers, so a 1% error in the slope becomes several percent in C. Refine
    % it instead against the WHOLE E3 record -- scan C, re-simulate the true
    % nonlinear model, and keep the value that reproduces the logged cart
    % velocity best. B and b1 follow from C through the ratios E1 measured,
    % which are accurate to a fraction of a percent.
    C = refine_C(C0, k_BC, b1_C, A, b0, F3, t3, v3, g);
    B  = k_BC*C;
    b1 = b1_C*C;

    % ---- report -----------------------------------------------------------
    p = params_from_model(A, B, C, b0, b1, g);

    fprintf('\n=== Identified plant ===\n\n');
    fprintf('  free-swing period   %8.4f s   (%.4f rad/s)\n', 2*T_half, w_n);
    fprintf('  envelope decay      %8.4f 1/s\n\n', sigma);
    fprintf('  A = M + m     %10.4f kg      total moving mass\n', A);
    fprintf('  B = m*l       %10.4f kg m    coupling\n', B);
    fprintf('  C = I + m l^2 %10.4f kg m^2  pendulum inertia about the pivot\n', C);
    fprintf('  b0            %10.4f N/(m/s)\n', b0);
    fprintf('  b1            %10.4f N m/(rad/s)\n\n', b1);
    fprintf('  equivalent pendulum: %.4f kg bob at %.4f m (cart %.4f kg)\n', p.m, p.l, p.M);
    fprintf('  open-loop unstable pole at %+.3f rad/s (tilt doubles every %.0f ms)\n\n', ...
        max(real(eig(linear_model_single(p, 'both')))), ...
        1000*log(2)/max(real(eig(linear_model_single(p, 'both')))));

    q = params_single();
    fprintf('  for comparison, the project''s design plant:\n');
    fprintf('    A %8.4f   B %8.4f   C %8.4f   b0 %.4f   b1 %.4f\n', ...
        q.M+q.m, q.m*q.l, q.I+q.m*q.l^2, q.b0, q.b1);
    d = max(abs([A/(q.M+q.m), B/(q.m*q.l), C/(q.I+q.m*q.l^2)] - 1));
    if d < 0.05
        fprintf('    within %.1f%% -- the shipped gains apply as they are.\n\n', 100*d);
    else
        fprintf('    differs by up to %.0f%% -- pass this struct to simscape_setup(p)\n', 100*d);
        fprintf('    so the gains are redesigned for YOUR plant.\n\n');
    end
end

% =====================================================================
function C = refine_C(C0, k, b1_C, A, b0, F, t, v, g)
% Scan C, simulate the full nonlinear plant from hanging rest under the same
% constant force, and keep whichever value reproduces the logged cart velocity.
% A coarse pass over a factor of two either way, then a fine pass around the
% winner -- more than enough for a parameter the loop is not sensitive to.
    C = C0;
    for pass = 1:2
        if pass == 1
            cand = C0*logspace(-0.30, 0.30, 21);   % x0.5 .. x2
        else
            w = (cand(2)/cand(1)) - 1;
            cand = C*linspace(1-2*w, 1+2*w, 21);
        end
        err = inf(size(cand));
        for i = 1:numel(cand)
            Ci = cand(i); Bi = k*Ci;
            if Bi^2 >= 0.999*A*Ci, continue; end        % non-physical
            try
                q = params_from_model(A, Bi, Ci, b0, b1_C*Ci, g);
            catch
                continue;
            end
            vs = sim_v(q, F, t);
            err(i) = sqrt(mean((vs - v).^2));
        end
        [~, j] = min(err);
        if ~isfinite(err(j)), C = C0; return; end
        C = cand(j);
    end
end

function vs = sim_v(q, F, t)
% Cart velocity under a constant force from hanging rest, on the true model.
    dt = min(1e-3, median(diff(t)));
    tt = (t(1):dt:t(end))';
    z = [0; pi; 0; 0]; V = zeros(numel(tt),1);
    for i = 1:numel(tt)-1
        z = rk4_step(@dynamics_single, z, F, dt, q);
        V(i+1) = z(3);
    end
    vs = interp1(tt, V, t, 'linear', 'extrap');
end
