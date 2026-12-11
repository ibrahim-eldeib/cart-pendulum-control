%% TRIAL 4 -- Optimal state feedback: LQR
%
% Pole placement (trial 3) makes you choose the closed-loop poles and then
% presents the bill in force. LQR inverts that: you state the trade-off you
% care about -- how much you mind state error versus how much you mind control
% effort -- and the poles come out as a consequence.
%
%       minimize  J = integral ( x'Q x + u'R u ) dt      ->   u = -Kx
%
% Three things are worth doing here beyond calling lqr():
%
%   A. Choose Q and R by a principle (Bryson's rule) rather than by taste, so
%      the weights mean something physical.
%   B. Sweep R to trace the whole speed-versus-force trade-off curve, and pick
%      the design that fits the +-6 N actuator instead of hoping it does.
%   C. Measure the ROBUSTNESS MARGINS. LQR has a famous guarantee: at the plant
%      input, gain margin from -6 dB to infinity and phase margin at least 60
%      degrees, for every Q and R. This trial verifies that numerically rather
%      than quoting it -- and trial 6 shows it evaporating when the state has
%      to be estimated.
%
% Produces: trial4_lqr.png
% Run time: seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 4: LQR state feedback ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);

%% A. Weights from Bryson's rule
%
% Bryson: weight each state by 1/(largest acceptable value)^2, and the input by
% 1/(largest acceptable input)^2. That turns "what do I actually care about"
% into numbers, and makes Q and R dimensionally sensible instead of arbitrary.
x_max_ok  = 0.30;             % m      cart excursion we are willing to see
th_max_ok = deg2rad(6);       % rad    tilt we are willing to see
xd_max_ok = 0.80;             % m/s
td_max_ok = 1.50;             % rad/s
u_max_ok  = p.u_max;          % N      the actual actuator limit

% The weights and the R sweep live in nominal_design_single.m, so that every
% other trial can obtain the same gain without having to run this one first.
[K_lqr, Qb, Rb, sweep] = nominal_design_single(p);

fprintf('A. Bryson-rule weights (weight = 1/max_acceptable^2)\n');
fprintf('   acceptable: x %.2f m, theta %.0f deg, xdot %.2f m/s, thetadot %.2f rad/s, u %.1f N\n', ...
    x_max_ok, rad2deg(th_max_ok), xd_max_ok, td_max_ok, u_max_ok);
fprintf('   Q = diag([%.2f  %.2f  %.2f  %.2f]),  R = %.4f\n\n', diag(Qb), Rb);

Kb = lqr(A, B, Qb, Rb);
fprintf('   K = [%s]\n', sprintf('%8.3f ', Kb));
fprintf('   closed-loop poles: %s\n\n', sprintf('%+.2f ', sort(real(eig(A - B*Kb)))));

%% B. Sweep the trade-off
%
% Scale R up and down from the Bryson value. Large R = expensive control =
% gentle, slow. Small R = cheap control = fast, forceful. Every point on this
% curve is optimal for SOME trade-off; the engineering is choosing which.
fprintf('B. Trade-off sweep (R scaled about the Bryson value)\n');
fprintf('   %8s %10s %10s %12s %9s %9s %8s\n', ...
    'R factor', 'ts(2%)', 'peak|u|', 'slowest pole', 'GM(dB)', 'PM(deg)', 'Smax');

theta0 = deg2rad(5);
z0 = [0; theta0; 0; 0];
dt = 1e-4; T = 8; nst = round(T/dt); t = (0:nst)'*dt;

rfac = [sweep.rfac];
for i = 1:numel(sweep)
    sweep(i).m = loop_margins(A, B, sweep(i).K);
    fprintf('   %8.2f %10.2f %10.2f %12.2f %9.1f %9.1f %8.2f\n', ...
        sweep(i).rfac, sweep(i).ts, sweep(i).peaku, sweep(i).slowest_pole, ...
        sweep(i).m.GM_dB, sweep(i).m.PM_deg, sweep(i).m.Smax);
end
t = sweep(1).t;

feasible = find([sweep.chosen], 1);
fprintf('\n   Actuator limit %.1f N: the fastest design that stays inside it is\n', p.u_max);
fprintf('   R factor %.2f (peak %.2f N, settles in %.2f s).\n\n', ...
    sweep(feasible).rfac, sweep(feasible).peaku, sweep(feasible).ts);

%% C. The LQR robustness guarantee, checked
%
% Kalman's return-difference inequality |1 + L(jw)| >= 1 holds for every LQR
% loop. Geometrically the Nyquist curve never enters the unit circle centred on
% -1, and that single fact implies:
%       gain margin  : -6 dB to +infinity
%       phase margin : at least 60 degrees
%       peak sensitivity |S| <= 1
% None of that depends on Q or R. Verify it across the sweep:
fprintf('C. LQR guarantee check across the sweep\n');
ok = true;
for i = 1:numel(rfac)
    m = sweep(i).m;
    good = (m.PM_deg >= 59.9) && (m.Smax <= 1.001);
    ok = ok && good;
    fprintf('   R factor %6.2f : PM = %5.1f deg (>= 60?), Smax = %.3f (<= 1?)  %s\n', ...
        rfac(i), m.PM_deg, m.Smax, pick(good, 'ok', 'VIOLATED'));
end
if ok
    fprintf('   PASS -- every LQR design meets the guarantee, as theory says.\n');
    fprintf('   Compare trial 3: pole placement had one design at PM = 45 deg and\n');
    fprintf('   peak sensitivity 1.9. LQR cannot produce that.\n\n');
else
    fprintf('   Something is off -- the guarantee should hold for every Q, R.\n\n');
end

%% Nominal design carried forward
% Trials 5-9 obtain this same gain by calling nominal_design_single(p)
% themselves, so each of them runs standalone.
fprintf('Nominal design (trials 5-9 recompute this via nominal_design_single):\n');
fprintf('   K = [%s]\n', sprintf('%8.3f ', K_lqr));

%% Plot
figure('Color','w','Position',[80 80 1050 720]);
cols = lines(numel(rfac));

subplot(2,2,1); hold on;
for i = 1:numel(rfac)
    plot(t, rad2deg(sweep(i).Z(:,2)), 'LineWidth', 1.6, 'Color', cols(i,:));
end
grid on; xlabel('time (s)'); ylabel('\theta (deg)'); xlim([0 4]);
legend(arrayfun(@(r) sprintf('R x %g', r), rfac, 'UniformOutput', false));
title(sprintf('Angle recovery from %.0f\\circ', rad2deg(theta0)));

subplot(2,2,2); hold on;
for i = 1:numel(rfac)
    plot(t, sweep(i).U, 'LineWidth', 1.6, 'Color', cols(i,:));
end
plot([0 2], [ p.u_max  p.u_max], 'r:', 'LineWidth', 1.4);
plot([0 2], [-p.u_max -p.u_max], 'r:', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('u (N)'); xlim([0 1.5]);
title(sprintf('Force demand vs. the \\pm%.0f N limit', p.u_max));

subplot(2,2,3);
loglog([sweep.peaku], [sweep.ts], 'o-', 'Color', [0.1 0.18 0.35], ...
    'LineWidth', 1.8, 'MarkerFaceColor', [0.1 0.18 0.35]); hold on;
yl = ylim;
plot([p.u_max p.u_max], yl, 'r--', 'LineWidth', 1.4);
grid on; xlabel('peak force demand (N)'); ylabel('settling time (s)');
title('The trade-off curve (red = actuator limit)');

subplot(2,2,4); hold on;
th = linspace(0, 2*pi, 200);
plot(-1 + cos(th), sin(th), 'r--', 'LineWidth', 1.4);      % the forbidden circle
m = sweep(feasible).m;
plot(real(m.L), imag(m.L), 'LineWidth', 1.6, 'Color', [0.1 0.18 0.35]);
plot(real(m.L), -imag(m.L), 'LineWidth', 1.0, 'Color', [0.6 0.6 0.6]);
plot(-1, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 2);
grid on; axis equal; xlim([-3 2]); ylim([-2.5 2.5]);
xlabel('Re L(j\omega)'); ylabel('Im L(j\omega)');
title('Nyquist: LQR never enters the unit circle at -1');

print(gcf, 'trial4_lqr.png', '-dpng', '-r120');
fprintf('\nSaved trial4_lqr.png\n');
fprintf('=== trial 4 complete ===\n');
