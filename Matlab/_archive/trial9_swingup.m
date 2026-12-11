%% TRIAL 9 -- Swing-up: getting the pendulum into the linear design's basin
%
% Everything in trials 1-8 assumes the pendulum starts near upright. Something
% has to put it there. That something is a nonlinear controller -- energy
% shaping -- and this trial is the one genuinely nonlinear piece of the project.
% It matters here because the linear designs are useless without it: trial 8
% established a +-20 deg envelope, and the pendulum starts at 180 deg.
%
% THE CONSTRAINT. The cart may not exceed 1 m/s. That is a realistic limit for
% a belt- or screw-driven laboratory carriage, and it changes the problem
% completely -- so much so that the classical swing-up law cannot meet it.
%
% What this trial shows, in order:
%   A. The classical Astrom-Furuta bang-bang law, and the cart speed it needs.
%   B. Why the obvious fix (damp the cart harder) destroys the swing-up.
%   C. The fix that works, and why: energy enters through cart ACCELERATION,
%      not cart speed, so a fast low-amplitude cart oscillation pumps
%      efficiently while staying slow.
%   D. The complete manoeuvre inside 1 m/s, and how little margin is left.
%
% Produces: trial9_swingup.png, plus an on-screen animation of the manoeuvre.
% Run time: about a minute, plus ~8 s of animation.

clear; clc; close all;
ANIMATE = true;     % set false to skip the animation at the end of this trial

setup_project();
p = params_single();
[A, B] = linear_model_single(p, 'both');
[K_lqr_nom, Qb_nom, Rb_nom] = nominal_design_single(p);   % same gain as trial 4

fprintf('=== TRIAL 9: swing-up under a 1 m/s cart speed limit ===\n\n');
fprintf('Target: swing from hanging (180 deg) to upright, cart never above %.1f m/s,\n', p.v_max);
fprintf('force limited to %.1f N (%.0f%% of the %.2f N system weight).\n\n', ...
    p.u_max, 100*p.u_max/((p.M+p.m)*p.g), (p.M+p.m)*p.g);

dt = 1e-3; T = 30;
z0 = [0; pi - deg2rad(1); 0; 0];    % a degree off exact hanging: at exactly pi
                                    % the pump law produces no force at all
K_nom = K_lqr_nom;                    % the regulator from trial 4

%% A. The classical law, and what it costs in cart speed
%
% Astrom & Furuta: pump energy with bang-bang force in the direction that
% increases the pendulum's energy, plus a mild cart re-centering term.
%       u = -u_max sign(thetadot cos theta) sign(E_top - E) - kx x - kv xdot
fprintf('A. Classical bang-bang energy shaping (kx = 6, kv = 1)\n');
q = p; q.kx = 6.0; q.kv = 1.0;
[okA, thA, pvA, cvA, pxA, ~, tA, ZA, UA, MA] = swingup_run(z0, dt, T, p, ...
    @(z) swingup_controller_single(z, q, K_nom));
fprintf('   swings up: %s, hand-off at t = %.2f s\n', pick(okA,'yes','no'), thA);
fprintf('   peak cart speed: %.3f m/s during pumping, %.3f m/s during the catch\n', pvA, cvA);
fprintf('   -> %.2fx the %.1f m/s limit. The classical law is not usable here.\n\n', ...
    max(pvA,cvA)/p.v_max, p.v_max);

%% B. The obvious fix, and why it fails
%
% If the cart is too fast, damp it: raise kv. Sweep it.
fprintf('B. The obvious fix: damp the cart harder\n');
fprintf('   %6s %10s %12s   %s\n', 'kv', 'peak |v|', 'swings up?', 'note');
for kv = [1 3 6 10]
    q = p; q.kx = 6.0; q.kv = kv;
    [ok, ~, pv, cv] = swingup_run(z0, dt, T, p, @(z) swingup_controller_single(z, q, K_nom));
    if ok, note = ''; else, note = 'never reaches the top'; end
    fprintf('   %6.1f %10.3f %12s   %s\n', kv, max(pv,cv), pick(ok,'yes','NO'), note);
end
fprintf('\n   Every setting slow enough to respect 1 m/s fails to swing up at all.\n');
fprintf('   The reason is that kv damps exactly the cart motion the pump depends\n');
fprintf('   on: the term meant to enforce the constraint is fighting the term\n');
fprintf('   meant to do the job. Constraining the cart this way starves the pump.\n\n');

%% C. The fix that works
%
% Differentiating the pendulum's energy along the true dynamics gives
%       dE/dt = -l m cos(theta) thetadot xddot ,
% so energy enters through cart ACCELERATION, not cart speed. Speed is merely
% what accumulates when acceleration is held in one direction for a long time.
%
% The classical law switches at the pendulum's frequency, so the cart
% accelerates one way for a whole half-swing and reaches a high speed. Instead,
% command the cart VELOCITY to a square wave that flips with the pendulum
% phase, and track it with a fast inner loop:
%       v_ref = -V sign(thetadot cos theta),    u = kp (v_ref - xdot) - kx x
% Speed is then bounded by construction at V, while each flip delivers a large
% acceleration exactly when it does the most good.
V     = 1.00;      % velocity reference, at the limit
kp    = 40;        % inner velocity loop gain
kx    = 0.5;       % gentle re-centering
kbrk  = 400;       % extra braking if the tracking transient overshoots V
gate_deg = 8; gate_w = 1.5;         % hand-off window
R_catch  = 300;                     % catch gain: gentler than the regulator

K_catch = lqr(A, B, Qb_nom, Rb_nom*R_catch);

fprintf('C. Velocity-reference pump (V = %.2f m/s, kp = %.0f)\n', V, kp);
ctrl = @(z) swingup_pump(z, p, K_catch, V, kp, kx, kbrk, gate_deg, gate_w);
[okC, thC, pvC, cvC, pxC, puC, tC, ZC, UC, MC] = swingup_run(z0, dt, T, p, ctrl);

fprintf('   swings up: %s, hand-off at t = %.2f s\n', pick(okC,'yes','no'), thC);
fprintf('   peak cart speed: %.3f m/s pumping, %.3f m/s catching\n', pvC, cvC);
fprintf('   peak |x| %.3f m (rail +-%.1f m), peak force %.2f N\n\n', pxC, p.x_max, puC);

% The catch gain had to be relaxed. Measure the same hand-off caught by the
% trial-4 regulator instead, to show why.
ctrl_nom = @(z) swingup_pump(z, p, K_nom, V, kp, kx, kbrk, gate_deg, gate_w);
[okN, ~, pvN, cvN] = swingup_run(z0, dt, T, p, ctrl_nom);
fprintf('   Note the catch gain. Feeding the SAME hand-off to the trial-4\n');
fprintf('   regulator (R x 10) instead gives a catch peak of %.3f m/s -- %s the\n', ...
    cvN, pick(cvN > p.v_max, 'over', 'within'));
fprintf('   %.1f m/s limit -- because that gain is tuned for fast regulation, not\n', p.v_max);
fprintf('   for a slow cart. Relaxing to R x %d brings the catch to %.3f m/s.\n', R_catch, cvC);
fprintf('   The speed limit reaches back and constrains the LINEAR design too:\n');
fprintf('   the two phases cannot be tuned independently.\n\n');

%% D. How much margin is left?
%
% Trim the velocity reference below the limit and the pump stops working. That
% is the useful measurement: it says whether the constraint is comfortable or
% marginal.
fprintf('D. Margin check: lower the velocity reference\n');
fprintf('   %6s %10s %12s\n', 'V', 'peak |v|', 'swings up?');
for Vt = [1.00 0.99 0.98 0.95]
    c = @(z) swingup_pump(z, p, K_catch, Vt, kp, kx, kbrk, gate_deg, gate_w);
    [ok, ~, pv, cv] = swingup_run(z0, dt, T, p, c);
    fprintf('   %6.2f %10.3f %12s\n', Vt, max(pv,cv), pick(ok,'yes','NO'));
end
fprintf('\n   The swing-up sits right at the feasibility boundary: 1.00 m/s works,\n');
fprintf('   0.99 does not. This plant needs essentially the whole speed budget to\n');
fprintf('   get up, so there is no margin for a slower cart -- only for a stronger\n');
fprintf('   motor or a longer pendulum.\n\n');

fprintf('SUMMARY\n');
fprintf('   classical law      : peak %.3f m/s  (%.0f%% over the limit)\n', ...
    max(pvA,cvA), 100*(max(pvA,cvA)/p.v_max - 1));
fprintf('   velocity-ref pump  : peak %.3f m/s  (%.1f%% over)\n', ...
    max(pvC,cvC), 100*(max(pvC,cvC)/p.v_max - 1));
fprintf('   hand-off %.2f s, upright and settled, cart within %.2f m of centre.\n', thC, pxC);


%% Plot
figure('Color','w','Position',[80 80 1050 760]);
thw = mod(ZC(:,2)+pi, 2*pi) - pi;

subplot(3,2,1);
plot(tC, rad2deg(thw), 'LineWidth', 1.5, 'Color', [0.1 0.18 0.35]); grid on;
ylabel('\theta (deg)'); title('Swing-up: 180\circ \rightarrow 0\circ');

subplot(3,2,2);
plot(tC, ZC(:,1), 'LineWidth', 1.5, 'Color', [0 0.35 0.7]); hold on;
plot([0 T], [ p.x_max  p.x_max], 'r:'); plot([0 T], [-p.x_max -p.x_max], 'r:');
grid on; ylabel('cart x (m)'); title(sprintf('Cart position (rail \\pm%.1f m)', p.x_max));

subplot(3,2,3);
plot(tC, ZC(:,3), 'LineWidth', 1.5, 'Color', [0 0.5 0.2]); hold on;
plot([0 T], [ p.v_max  p.v_max], 'r--', 'LineWidth', 1.3);
plot([0 T], [-p.v_max -p.v_max], 'r--', 'LineWidth', 1.3);
grid on; ylabel('cart speed (m/s)');
title(sprintf('Cart speed: peak %.3f m/s against a %.1f m/s limit', max(pvC,cvC), p.v_max));

subplot(3,2,4);
plot(tA, ZA(:,3), 'LineWidth', 1.3, 'Color', [0.85 0.33 0.10]); hold on;
plot([0 T], [ p.v_max  p.v_max], 'r--', 'LineWidth', 1.3);
plot([0 T], [-p.v_max -p.v_max], 'r--', 'LineWidth', 1.3);
grid on; ylabel('cart speed (m/s)');
title(sprintf('Classical law for comparison: peak %.2f m/s', max(pvA,cvA)));

subplot(3,2,5);
plot(tC(1:end-1), UC, 'LineWidth', 1.1, 'Color', [0.4 0.2 0.5]); hold on;
plot([0 T], [ p.u_max  p.u_max], 'r:'); plot([0 T], [-p.u_max -p.u_max], 'r:');
grid on; xlabel('time (s)'); ylabel('u (N)'); title('Control force');

subplot(3,2,6);
plot(tC(1:end-1), MC, 'k', 'LineWidth', 1.5); ylim([-0.2 1.2]); grid on;
set(gca, 'YTick', [0 1], 'YTickLabel', {'pump','LQR catch'});
xlabel('time (s)'); title('Controller mode');

print(gcf, 'trial9_swingup.png', '-dpng', '-r120');
fprintf('\nSaved trial9_swingup.png\n');

%% Animation
%
% The plots above show that the cart never exceeds 1 m/s, but not what the
% manoeuvre looks like. Watch it: the cart shuffles back and forth under the
% pendulum, reversing every half-swing, rather than making one long dash. That
% shuffling is the whole trick -- each reversal is a large acceleration, which
% is what feeds energy in, while the speed between reversals stays bounded.
% The rod turns green at the hand-off, where the LQR catch takes over.
if ANIMATE
    fprintf('\nAnimating the swing-up (1.5x real time). Close the window to stop.\n');
    ns = min(numel(tC), round((thC + 4)/dt));      % up to 4 s past the hand-off
    animate_single(tC(1:ns), ZC(1:ns,:), p, ...
        'title', sprintf('Swing-up within %.1f m/s, then LQR catch', p.v_max), ...
        'speed', 1.5, 'u', UC(1:ns-1), 'mode', MC(1:ns-1));
end

fprintf('=== trial 9 complete ===\n');
