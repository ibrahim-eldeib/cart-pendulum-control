%% TRIAL 8 -- Do the linear designs survive the real plant?
%
% Trials 3-7 are all linear designs, validated against a linear model. This
% trial puts them on the nonlinear plant with a saturating actuator and asks
% the only question that matters at the end: over what range do they still work?
%
%   A. Largest recoverable tilt, LQR state feedback, saturated at +-6 N.
%   B. The same for LQG output feedback (the controller now has to estimate
%      the state as well, from noisy measurements).
%   C. Sample rate: the controller runs discretely on real hardware. How slow
%      can it be before the loop falls over?
%   D. A summary of where the linear design is trustworthy.
%
% The headline is that the honest operating envelope is much smaller than the
% linear analysis suggests, and the thing that shrinks it is actuator
% saturation, not the curvature of sin(theta).
%
% Produces: trial8_validation.png, plus an on-screen animation of the recovery.
% Run time: a couple of minutes, plus ~8 s of animation.

clear; clc; close all;
ANIMATE = true;     % set false to skip the animation at the end of this trial

setup_project();
p = params_single();

fprintf('=== TRIAL 8: validation on the nonlinear plant ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);
K  = nominal_design_single(p);      % same gain as trial 4, recomputed
Lk = nominal_kalman_single(p);      % same filter as trial 6, recomputed

dt = 1e-3;
sat = @(u) max(min(u, p.u_max), -p.u_max);

%% A. Largest recoverable tilt, LQR with full state feedback
fprintf('A. LQR state feedback on the NONLINEAR plant, force saturated at %.1f N\n', p.u_max);
fprintf('   %10s %12s %12s %12s   %s\n', 'tilt (deg)', 'peak |u|', 'peak |x|', 'final (deg)', 'result');

tilts = [2 5 10 15 20 25 30];
okA = false(size(tilts));
for i = 1:numel(tilts)
    z = [0; deg2rad(tilts(i)); 0; 0];
    pu = 0; px = 0;
    for k = 1:round(10/dt)
        u = sat(-K*z);
        z = rk4_step(@dynamics_single, z, u, dt, p);
        pu = max(pu, abs(u)); px = max(px, abs(z(1)));
    end
    thw = mod(z(2)+pi, 2*pi) - pi;
    okA(i) = abs(rad2deg(thw)) < 1 && px < p.x_max;
    fprintf('   %10.0f %12.2f %12.3f %12.3f   %s\n', ...
        tilts(i), pu, px, rad2deg(thw), pick(okA(i), 'recovers', 'FALLS'));
end
last_ok = tilts(find(okA, 1, 'last'));
fprintf('\n   Largest recovered tilt: %d deg.\n', last_ok);
fprintf('   Note what limits it. At small tilts the peak force sits below %.1f N\n', p.u_max);
fprintf('   and the loop behaves as designed; past that the demand saturates, the\n');
fprintf('   loop stops being the linear system it was designed as, and it falls.\n');
fprintf('   The linear model itself is still decent at these angles (trial 1 put\n');
fprintf('   its error at a few percent up to 20 deg) -- saturation is the binding\n');
fprintf('   constraint, not curvature.\n\n');

%% B. LQG output feedback on the nonlinear plant
fprintf('B. LQG output feedback (estimated state, noisy encoders)\n');
sigma_x  = 2e-4; sigma_th = deg2rad(0.05);
randn('seed', 5);
fprintf('   %10s %12s %12s   %s\n', 'tilt (deg)', 'peak |u|', 'final (deg)', 'result');
okB = false(size(tilts));
for i = 1:numel(tilts)
    z  = [0; deg2rad(tilts(i)); 0; 0];
    zh = [0; deg2rad(tilts(i)); 0; 0];       % seeded from the first measurement
    pu = 0;
    for k = 1:round(10/dt)
        u  = sat(-K*zh);
        y  = C*z + [sigma_x*randn; sigma_th*randn];
        z  = rk4_step(@dynamics_single, z, u, dt, p);
        zh = zh + dt*(A*zh + B*u + Lk*(y - C*zh));
        pu = max(pu, abs(u));
    end
    thw = mod(z(2)+pi, 2*pi) - pi;
    okB(i) = abs(rad2deg(thw)) < 1;
    fprintf('   %10.0f %12.2f %12.3f   %s\n', ...
        tilts(i), pu, rad2deg(thw), pick(okB(i), 'recovers', 'FALLS'));
end
lastB = tilts(find(okB, 1, 'last'));
fprintf('\n   Largest recovered tilt with output feedback: %d deg (state feedback: %d deg).\n', ...
    lastB, last_ok);
if lastB >= last_ok
    fprintf('   Output feedback loses nothing here, and the reason is the seeding: the\n');
    fprintf('   observer is started from the first measurement rather than from zero,\n');
    fprintf('   so it never spends the critical opening moments believing the wrong\n');
    fprintf('   thing (trial 5C measured what that mistake costs). The envelope is\n');
    fprintf('   set by saturation, which affects both designs identically.\n\n');
else
    fprintf('   Estimating the state costs envelope: the observer needs a moment to\n');
    fprintf('   converge, and that moment is spent applying a slightly wrong force.\n\n');
end

%% C. Sample rate
%
% A digital controller holds its output between samples. The rule of thumb says
% an unstable plant needs several samples per doubling time (~135 ms here), so
% intuition says slow sampling should fail quickly. It does not, and the reason
% is worth understanding: what actually matters is how much PHASE the hold costs
% at the loop's crossover frequency, compared with the margin the design has.
% Tested at two tilts, since a rate that copes with a small disturbance need not
% cope with a large one.
fprintf('C. Sample rate (zero-order hold, LQR state feedback)\n');
fprintf('   %10s %10s   %14s   %14s\n', 'Ts (ms)', 'rate (Hz)', 'from 5 deg', 'from 15 deg');
Tss = [1 5 10 20 50 100 200];
okC = false(size(Tss)); okC15 = false(size(Tss));
for i = 1:numel(Tss)
    Ts = Tss(i)/1000;
    nsub = max(1, round(Ts/2e-4));
    h = Ts/nsub;
    res = false(1,2); tl = [5 15];
    for c = 1:2
        z = [0; deg2rad(tl(c)); 0; 0];
        for k = 1:round(10/Ts)
            u = sat(-K*z);
            for j = 1:nsub
                z = rk4_step(@dynamics_single, z, u, h, p);
            end
        end
        thw = mod(z(2)+pi, 2*pi) - pi;
        res(c) = abs(rad2deg(thw)) < 1 && abs(z(1)) < p.x_max;
    end
    okC(i) = res(1); okC15(i) = res(2);
    fprintf('   %10.0f %10.0f   %14s   %14s\n', Tss(i), 1/Ts, ...
        pick(res(1), 'holds', 'FALLS'), pick(res(2), 'holds', 'FALLS'));
end
slow5  = Tss(find(okC,   1, 'last'));
slow15 = Tss(find(okC15, 1, 'last'));

% Why is it this tolerant? A zero-order hold adds roughly Ts/2 of delay, i.e. a
% phase lag of about w*Ts/2 at frequency w. Compare that lag at the loop's gain
% crossover against the phase margin measured in trial 4: the loop survives as
% long as the hold has not eaten the margin.
m = loop_margins(A, B, K);
fprintf('\n   Both tilts survive down to %.0f Hz and fail at %.0f Hz -- far more\n', ...
    1000/slow15, 1000/Tss(find(~okC15, 1, 'first')));
fprintf('   tolerant than the "several samples per doubling" rule of thumb suggests\n');
fprintf('   (the tilt doubles every %.0f ms). The reason is the phase margin:\n', 1000*log(2)/5.1166);
fprintf('   crossover is at %.2f rad/s with %.0f deg of margin, and a zero-order\n', m.wc, m.PM_deg);
fprintf('   hold costs about w*Ts/2 of phase there:\n');
fprintf('   %10s %14s %16s\n', 'Ts (ms)', 'ZOH lag (deg)', 'margin left (deg)');
for i = 1:numel(Tss)
    lag = m.wc*(Tss(i)/1000)/2 * 180/pi;
    fprintf('   %10.0f %14.1f %16.1f\n', Tss(i), lag, m.PM_deg - lag);
end
fprintf('   The loop falls right about where the hold has consumed the whole\n');
fprintf('   margin, which is the useful way to choose a rate: pick one whose phase\n');
fprintf('   cost is a small fraction of the margin you designed for.\n');
fprintf('   At 200 Hz the hold costs %.1f deg of %.0f -- negligible, and the\n', ...
    m.wc*0.005/2*180/pi, m.PM_deg);
fprintf('   discrete implementation stops being a design consideration.\n\n');

%% D. Summary
fprintf('D. WHERE THE LINEAR DESIGN IS TRUSTWORTHY\n');
fprintf('   * angle          : up to about %d deg with full state feedback,\n', last_ok);
fprintf('                      about %d deg through the observer\n', lastB);
fprintf('   * binding limit  : actuator saturation, not model curvature\n');
fprintf('   * sample rate    : survives to %.0f Hz, but only because the loop has\n', 1000/slow15);
fprintf('                      %.0f deg of phase margin to spend; run at 200 Hz\n', m.PM_deg);
fprintf('   * outside it     : the loop is no longer the system that was designed,\n');
fprintf('                      and none of the linear guarantees apply\n');

%% Plot
figure('Color','w','Position',[80 80 1050 720]);

subplot(2,2,1);
z = [0; deg2rad(last_ok); 0; 0]; nT = round(4/dt);
Zs = zeros(nT+1,4); Us = zeros(nT+1,1); Zs(1,:) = z';
for k = 1:nT
    u = sat(-K*z); z = rk4_step(@dynamics_single, z, u, dt, p);
    Zs(k+1,:) = z'; Us(k+1) = u;
end
tt = (0:nT)'*dt;
plot(tt, rad2deg(Zs(:,2)), 'LineWidth', 1.8, 'Color', [0.1 0.18 0.35]);
grid on; xlabel('time (s)'); ylabel('\theta (deg)');
title(sprintf('Largest recovered tilt: %d\\circ', last_ok));

subplot(2,2,2);
plot(tt, Us, 'LineWidth', 1.5, 'Color', [0 0.5 0.2]); hold on;
plot([0 4], [ p.u_max  p.u_max], 'r:', 'LineWidth', 1.4);
plot([0 4], [-p.u_max -p.u_max], 'r:', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('u (N)'); xlim([0 1.5]);
title('Saturated for the first part of the recovery');

subplot(2,2,3);
bar(double([okA(:), okB(:)]));
set(gca, 'XTickLabel', arrayfun(@(x) sprintf('%d', x), tilts, 'UniformOutput', false));
ylim([0 1.4]); grid on;
xlabel('initial tilt (deg)'); ylabel('recovers (1) / falls (0)');
legend('state feedback', 'output feedback (LQG)', 'Location', 'northeast');
title('Operating envelope on the nonlinear plant');

subplot(2,2,4);
semilogx(1000./Tss, double(okC), 'o-', 'LineWidth', 1.8, ...
    'Color', [0.85 0.33 0.10], 'MarkerFaceColor', [0.85 0.33 0.10]); hold on;
semilogx(1000./Tss, double(okC15) - 0.04, 's--', 'LineWidth', 1.6, ...
    'Color', [0.1 0.18 0.35], 'MarkerFaceColor', [0.1 0.18 0.35]);
ylim([-0.3 1.3]); grid on;
set(gca, 'YTick', [0 1], 'YTickLabel', {'falls','holds'});
xlabel('controller rate (Hz)'); legend('from 5\circ', 'from 15\circ', 'Location', 'east');
title('Sample rate needed (worst case decides)');

print(gcf, 'trial8_validation.png', '-dpng', '-r120');
fprintf('\nSaved trial8_validation.png\n');

%% Animation
%
% The recovery from the largest survivable tilt, at half speed. Two things are
% visible here that no plot in this project shows directly: the cart drives
% straight UNDERNEATH the falling pendulum to get back under its centre of
% mass, and the force arrow is pinned at the +-6 N limit for the opening
% moments -- which is exactly why the envelope ends where it does. Past this
% tilt the arrow simply cannot get any longer.
if ANIMATE
    fprintf('\nAnimating the %d deg recovery (0.5x real time). Close the window to stop.\n', last_ok);
    animate_single(tt, Zs, p, ...
        'title', sprintf('Recovery from %d\\circ, force saturated at \\pm%.0f N', last_ok, p.u_max), ...
        'speed', 0.5, 'u', Us);
end

fprintf('=== trial 8 complete ===\n');
