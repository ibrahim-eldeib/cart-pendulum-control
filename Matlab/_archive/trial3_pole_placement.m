%% TRIAL 3 -- State feedback by pole placement
%
% The plant is controllable (trial 2), so the closed-loop poles can be put
% anywhere. This trial asks what "anywhere" costs.
%
% Four designs, differing only in how aggressively the poles are pushed left.
% For each we measure settling time, the peak force demanded, and the
% robustness margins at the plant input.
%
% The lesson is the trade-off: moving the poles left buys speed and pays for it
% in force, steeply. Only the gentlest design here stays inside the +-6 N
% actuator limit; the rest would saturate on the real rig and stop behaving
% like the design at all. Pole placement gives no warning about that -- you
% asked for poles, it gave you poles. Trial 4 shows what LQR does differently.
%
% Robustness, though, is NOT simply worse as the poles move left: the gentle
% design has the WORST peak sensitivity of the four. Robustness follows the
% SHAPE of the pole pattern, not its speed, which is a good reason not to read
% too much into a label like "conservative".
%
% Produces: trial3_pole_placement.png
% Run time: seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 3: pole placement ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);
fprintf('Open-loop poles: %s\n', sprintf('%+.3f ', sort(real(eig(A)))));
fprintf('Fastest unstable pole: %+.3f rad/s\n\n', max(real(eig(A))));

%% Four pole selections
% Each set keeps a dominant complex pair (which sets the settling behaviour)
% plus two faster real poles, and the whole set is scaled by `speed`.
designs = struct( ...
    'name',  {'gentle', 'moderate', 'fast', 'aggressive'}, ...
    'speed', {0.5, 1.0, 2.0, 4.0});

base_poles = [-2+2i, -2-2i, -6, -8];      % scaled by `speed`

theta0 = deg2rad(5);      % a linear design deserves a small-signal test
z0     = [0; theta0; 0; 0];
dt = 1e-4; T = 6; nst = round(T/dt); t = (0:nst)'*dt;

results = struct();
fprintf('%-14s %-34s %10s %10s %9s %9s %8s\n', ...
    'design', 'closed-loop poles', 'ts(2%)', 'peak|u|', 'GM(dB)', 'PM(deg)', 'Smax');

for d = 1:numel(designs)
    pol = base_poles * designs(d).speed;
    K   = place(A, B, pol);

    % linear closed-loop response from the test tilt
    Acl = A - B*K;
    z = z0; Z = zeros(nst+1,4); Z(1,:) = z'; U = zeros(nst+1,1); U(1) = -K*z;
    for k = 1:nst
        z = z + dt*(Acl*z);
        Z(k+1,:) = z'; U(k+1) = -K*z;
    end

    % 2% settling time on the angle
    env = abs(Z(:,2)) > 0.02*abs(theta0);
    its = find(env, 1, 'last');
    ts  = t(min(its+1, numel(t)));

    m = loop_margins(A, B, K);

    fprintf('%-14s %-34s %10.2f %10.2f %9.1f %9.1f %8.2f\n', ...
        designs(d).name, sprintf('%+.1f ', real(pol)), ts, max(abs(U)), ...
        m.GM_dB, m.PM_deg, m.Smax);

    results(d).name = designs(d).name;
    results(d).K = K; results(d).t = t; results(d).Z = Z; results(d).U = U;
    results(d).ts = ts; results(d).peaku = max(abs(U)); results(d).m = m;
end

fprintf('\nActuator limit is %.1f N.\n', p.u_max);
for d = 1:numel(designs)
    if results(d).peaku > p.u_max
        fprintf('  %-13s peak demand %.1f N = %.1fx the limit -> would SATURATE\n', ...
            results(d).name, results(d).peaku, results(d).peaku/p.u_max);
    else
        fprintf('  %-13s peak demand %.1f N: within the limit\n', ...
            results(d).name, results(d).peaku);
    end
end

fprintf('\nWhat this shows:\n');
fprintf('  * Speed costs force, steeply. Doubling the pole speed multiplies the\n');
fprintf('    peak demand several-fold: the same tilt has to be arrested in half\n');
fprintf('    the time.\n');
fprintf('  * Robustness does not simply degrade with speed. The gentle design has\n');
fprintf('    the WORST peak sensitivity here (%.2f vs ~1.0 for the rest), because\n', results(1).m.Smax);
fprintf('    robustness follows the shape of the pole pattern, not its speed.\n');
fprintf('  * Pole placement never mentions the actuator. A design can look perfect\n');
fprintf('    in the eigenvalues and be unusable on hardware, and nothing in the\n');
fprintf('    method flags it -- you have to check, as above.\n');
fprintf('  * With one input the gain is uniquely determined by the pole choice,\n');
fprintf('    so there is no freedom left to trade force against speed once the\n');
fprintf('    poles are fixed. LQR (trial 4) inverts the problem: state the\n');
fprintf('    trade-off you want, and let the poles fall where they may.\n');

%% Plot
figure('Color','w','Position',[80 80 1050 720]);
cols = {[0.10 0.18 0.35], [0.85 0.33 0.10], [0.00 0.50 0.20], [0.55 0.15 0.55]};

subplot(2,2,1);
hold on;
for d = 1:numel(designs)
    plot(results(d).t, rad2deg(results(d).Z(:,2)), 'LineWidth', 1.7, 'Color', cols{d});
end
grid on; xlabel('time (s)'); ylabel('\theta (deg)'); xlim([0 3]);
legend(designs.name); title(sprintf('Angle recovery from %.0f\\circ', rad2deg(theta0)));

subplot(2,2,2);
hold on;
for d = 1:numel(designs)
    plot(results(d).t, results(d).Z(:,1), 'LineWidth', 1.7, 'Color', cols{d});
end
grid on; xlabel('time (s)'); ylabel('cart x (m)'); xlim([0 6]);
title('Cart excursion');

subplot(2,2,3);
hold on;
for d = 1:numel(designs)
    plot(results(d).t, results(d).U, 'LineWidth', 1.7, 'Color', cols{d});
end
plot([0 3], [ p.u_max  p.u_max], 'r:', 'LineWidth', 1.4);
plot([0 3], [-p.u_max -p.u_max], 'r:', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('u (N)'); xlim([0 1]);
title(sprintf('Force demand vs. the \\pm%.0f N limit', p.u_max));

subplot(2,2,4);
hold on;
for d = 1:numel(designs)
    pol = eig(A - B*results(d).K);
    plot(real(pol), imag(pol), 'x', 'MarkerSize', 11, 'LineWidth', 2, 'Color', cols{d});
end
pol0 = eig(A);
plot(real(pol0), imag(pol0), 'ko', 'MarkerSize', 8, 'LineWidth', 1.5);
grid on; xlabel('Re'); ylabel('Im');
title('Closed-loop poles (o = open loop)');

print(gcf, 'trial3_pole_placement.png', '-dpng', '-r120');
fprintf('\nSaved trial3_pole_placement.png\n');
fprintf('=== trial 3 complete ===\n');
