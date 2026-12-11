%% TRIAL 2 -- Open-loop structure: poles, zeros, controllability, observability
%
% Before designing anything, find out what the plant will and will not let you
% do. Three questions decide the whole rest of the project:
%
%   1. Where are the open-loop poles? (How unstable is it, and how fast?)
%   2. Is it controllable from the single force input? (Can we place the poles
%      anywhere at all?)
%   3. Which measurements make it observable? (What must we sense to be able
%      to build an observer -- trial 5?)
%
% Two results here shape everything downstream, and both are structural rather
% than numerical accidents:
%
%   * Measuring ONLY the pendulum angle leaves the cart position unobservable.
%     The reason is visible in A: its first column is all zeros, so nothing in
%     the dynamics depends on where the cart is. An observer fed only theta can
%     never know x.
%   * The cart-position output is NON-MINIMUM PHASE (a zero in the right half
%     plane). Its consequence shows up in CLOSED LOOP: any controller that
%     holds the pendulum up and moves the cart to a new position must first
%     drive the cart the WRONG WAY, to tip the pendulum into the direction of
%     travel. Section 5 measures that undershoot. It is unavoidable and it
%     caps the achievable position bandwidth (trial 7).
%
% Produces: trial2_openloop.png
% Run time: seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 2: open-loop analysis ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);

%% 1. Poles
lam = eig(A);
fprintf('1. OPEN-LOOP POLES\n');
for i = 1:n
    if abs(imag(lam(i))) < 1e-9
        tag = '';
        if real(lam(i)) > 1e-9
            tag = '   <-- UNSTABLE (this is the inverted pendulum)';
        elseif abs(lam(i)) < 1e-9
            tag = '   <-- integrator: nothing restores cart position';
        end
        fprintf('   %+10.4f%s\n', real(lam(i)), tag);
    else
        fprintf('   %+10.4f %+.4fi\n', real(lam(i)), imag(lam(i)));
    end
end
unstable = lam(real(lam) > 1e-9);
fprintf('\n   The unstable pole at %+.4f rad/s sets the time scale: the tilt\n', max(real(unstable)));
fprintf('   doubles roughly every %.0f ms, so any controller (and any sample\n', 1000*log(2)/max(real(unstable)));
fprintf('   rate) has to be comfortably faster than that.\n\n');

%% 2. Controllability
Co = ctrb(A, B);
fprintf('2. CONTROLLABILITY (single input: force on the cart)\n');
fprintf('   rank(ctrb) = %d of %d  -> %s\n', rank(Co), n, ...
    pick(rank(Co) == n, 'CONTROLLABLE: poles can be placed anywhere', 'NOT controllable'));
fprintf('   cond(ctrb) = %.3e\n', cond(Co));

% PBH test, pole by pole: [A - lambda*I, B] must have full row rank at every
% eigenvalue. This localises controllability to individual modes, which the
% rank test alone does not.
fprintf('   PBH test per mode:\n');
for i = 1:n
    r = rank([A - lam(i)*eye(n), B]);
    fprintf('      lambda = %+8.4f%+8.4fi : rank %d/%d %s\n', ...
        real(lam(i)), imag(lam(i)), r, n, pick(r == n, '(controllable)', '(UNCONTROLLABLE MODE)'));
end
fprintf('\n');

%% 3. Observability, for three different sensor choices
fprintf('3. OBSERVABILITY -- what do we have to measure?\n');
sets = {'both', 'x', 'theta'};
labels = {'y = [x; theta]  (two encoders)', 'y = x           (cart only)', 'y = theta       (angle only)'};
for s = 1:numel(sets)
    [~, ~, Cs, ~] = linear_model_single(p, sets{s});
    r = rank(obsv(A, Cs));
    fprintf('   %-32s rank(obsv) = %d/%d  %s\n', labels{s}, r, n, ...
        pick(r == n, '-> OBSERVABLE', '-> NOT observable'));
end
[~, ~, Cth] = linear_model_single(p, 'theta');
fprintf('\n   Angle-only is not observable, and the reason is structural: the first\n');
fprintf('   column of A is all zeros, so no state derivative depends on x. The cart\n');
fprintf('   position is invisible to the dynamics; measuring theta alone can never\n');
fprintf('   reveal it. The rig therefore needs a cart-position sensor, not just an\n');
fprintf('   angle encoder -- a modelling result with a direct hardware consequence.\n\n');

%% 4. Transmission zeros, computed from the Rosenbrock system matrix
%
% Zeros are the s where the system matrix loses rank:
%       P(s) = [ A - sI   B ]      rank drop  <=>  transmission zero
%              [   C      D ]
% which is the generalized eigenvalue problem  M v = s N v  with
%       M = [A B; C D],  N = [I 0; 0 0].
% Computing it this way (rather than calling tzero) is both portable and
% closer to the definition.
fprintf('4. TRANSMISSION ZEROS (per single output)\n');
for s = 1:2
    if s == 1
        [~, ~, Cs, Ds] = linear_model_single(p, 'x');     name = 'cart position x';
    else
        [~, ~, Cs, Ds] = linear_model_single(p, 'theta'); name = 'pendulum angle theta';
    end
    M = [A, B; Cs, Ds];
    N = blkdiag(eye(n), zeros(size(Ds,1), size(B,2)));
    zz = eig(M, N);
    zz = zz(isfinite(zz));
    zz = zz(abs(zz) < 1e6);
    fprintf('   output = %-22s zeros: ', name);
    if isempty(zz)
        fprintf('none\n');
    else
        fprintf('%s\n', sprintf('%+.4f ', sort(real(zz))));
        if any(real(zz) > 1e-6)
            fprintf('        -> RIGHT-HALF-PLANE zero at %+.4f: NON-MINIMUM PHASE.\n', max(real(zz)));
            fprintf('           In closed loop, moving the cart to a new position must\n');
            fprintf('           begin by driving it the WRONG WAY, to tip the pendulum into\n');
            fprintf('           the direction of travel. Section 5(b) measures that.\n');
        end
    end
end
fprintf('\n');

%% 5. What the poles and the RHP zero look like in the time domain
fprintf('5. TIME-DOMAIN CONSEQUENCES\n');
dt = 1e-4; T = 1.5;
nst = round(T/dt); t = (0:nst)'*dt;

% (a) the instability: released from 5 deg with no input, on both models
z_nl = [0; deg2rad(5); 0; 0];  Znl = zeros(nst+1,4); Znl(1,:) = z_nl';
z_li = z_nl;                   Zli = zeros(nst+1,4); Zli(1,:) = z_li';
for k = 1:nst
    z_nl = rk4_step(@dynamics_single, z_nl, 0, dt, p);
    z_li = z_li + dt*(A*z_li);
    Znl(k+1,:) = z_nl'; Zli(k+1,:) = z_li';
end
fprintf('   (a) released at 5 deg, no input: the tilt reaches %.0f deg within %.1f s.\n', ...
    rad2deg(Znl(end,2)), T);
fprintf('       Open loop there is nothing to stop it -- the +%.2f rad/s pole.\n\n', max(real(unstable)));

% (b) the RHP zero, seen where it actually matters: in closed loop.
% Stabilize with a state-feedback gain and command the cart to a new position.
% A minimum-phase plant would head straight for the target; this one cannot.
Kdemo = lqr(A, B, diag([4 60 0.5 4]), 0.05);
xref  = 0.2;
z     = zeros(4,1);
Tm    = 4; nm = round(Tm/dt); tm = (0:nm)'*dt;
Xm    = zeros(nm+1,1);
for k = 1:nm
    u = -Kdemo*(z - [xref;0;0;0]);
    z = z + dt*(A*z + B*u);
    Xm(k+1) = z(1);
end
[undershoot, iu] = min(Xm);
fprintf('   (b) commanded to move the cart to %+.2f m, the closed loop first goes\n', xref);
fprintf('       the WRONG WAY to %+.4f m (%.1f%% of the command) at t = %.2f s,\n', ...
    undershoot, 100*abs(undershoot)/xref, tm(iu));
fprintf('       before arriving at %+.4f m.\n', Xm(end));
fprintf('       That undershoot IS the right-half-plane zero. The cart has to\n');
fprintf('       accelerate away from the target to tip the pendulum toward it;\n');
fprintf('       no choice of gain removes it, and pushing for more bandwidth only\n');
fprintf('       makes it deeper. Trial 7 returns to this when tracking.\n');

%% Plot
figure('Color','w','Position',[80 80 1000 700]);

subplot(2,2,1);
plot(real(lam), imag(lam), 'x', 'MarkerSize', 12, 'LineWidth', 2, 'Color', [0.1 0.18 0.35]);
hold on; grid on;
yl = ylim; plot([0 0], yl, 'r--');
xlabel('Re'); ylabel('Im'); title('Open-loop poles (one in the RHP)');

subplot(2,2,2);
plot(t, rad2deg(Znl(:,2)), 'b', 'LineWidth', 1.7); hold on;
plot(t, rad2deg(Zli(:,2)), 'r--', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('\theta (deg)');
legend('nonlinear', 'linear', 'Location', 'northwest');
title('Released at 5\circ, no input');

subplot(2,2,3);
plot(tm, Xm, 'Color', [0 0.5 0.2], 'LineWidth', 1.8); hold on;
plot([0 Tm], [xref xref], 'k:');
plot([0 Tm], [0 0], 'k-');
plot(tm(iu), undershoot, 'rv', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
grid on; xlabel('time (s)'); ylabel('cart x (m)');
title('Non-minimum phase: the cart goes the wrong way first');
xlim([0 2.5]);

subplot(2,2,4);
plot(tm, Xm, 'Color', [0 0.5 0.2], 'LineWidth', 1.8); hold on;
plot([0 1], [0 0], 'k-');
plot(tm(iu), undershoot, 'rv', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
grid on; xlabel('time (s)'); ylabel('cart x (m)');
title(sprintf('Zoom on the undershoot (%.1f mm)', 1000*abs(undershoot)));
xlim([0 1]); ylim([1.5*undershoot, -3*undershoot]);

print(gcf, 'trial2_openloop.png', '-dpng', '-r120');
fprintf('\nSaved trial2_openloop.png\n');
fprintf('=== trial 2 complete ===\n');
