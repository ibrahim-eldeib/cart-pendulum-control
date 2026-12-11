%% RUN_DOUBLE  Double inverted pendulum on the cart: balance, MATLAB and Simscape.
%
% The companion of run_pendulum.m, in the same steps. Run it all, or section
% by section (Ctrl+Enter). The single pendulum's Pendulum.slx is not
% changed: step 1 builds Simscape/DoublePendulum.slx from a copy of it.
%
% Scope: BALANCE only. The double pendulum starts near upright and the LQR
% (with a Kalman filter on the three encoders) holds it there; swing-up
% stays a single-pendulum result.

%% 0. Nominal plant from the CAD (edit dpend_params.m to change it)
p0 = dpend_params;

%% 1. Build DoublePendulum.slx: a second rod hinged at the tip of the first
dpend_simscape('build', p0);

%% 2. Measure the plant from the model itself (six groups, both angle signs)
p = dpend_simscape('identify', p0);

%% 3. Design: structure, LQR, Kalman filter, envelope, robustness
S = dpend_design(p);

%% 4. MATLAB simulation and animation
r_kf = dpend_sim(S, p, [3 3], 'noise', true);            % filter, noisy encoders
dpend_animate(r_kf, p, 'title', 'Double pendulum: balance from 3 deg (LQR + Kalman, MATLAB)');

Sf = S; Sf.observer = 0;
r_push = dpend_sim(Sf, p, [0 0], 'push', 0.02);          % a tap on the cart at t = 2 s
dpend_animate(r_push, p, 'title', 'Double pendulum: push on the cart (MATLAB)');

%% 5. Install the controller in DoublePendulum.slx and run it there
dpend_simscape('install', S, p);
s_bal = dpend_simscape('run', S, p, [3 3]);
r_bal = dpend_sim(S, p, [3 3]);

fprintf('               settle    peak|x|   peak|F|   ok\n');
fprintf('  MATLAB       %5.2f s   %.3f m   %.3f N   %d\n', r_bal.t_settle, r_bal.peak_x, r_bal.peak_u, r_bal.ok);
fprintf('  Simscape     %5.2f s   %.3f m   %.3f N   %d\n', s_bal.t_settle, s_bal.peak_x, s_bal.peak_u, s_bal.ok);

figure('Name', 'Double pendulum: MATLAB vs Simscape', 'Color', 'w');
lbl = {'x (m)', '\theta_1 (deg)', '\theta_2 (deg)', 'F (N)'};
for i = 1:4
    subplot(4, 1, i); hold on; grid on;
    if i == 1, a = r_bal.Z(:,1); b = s_bal.Z(:,1);
    elseif i < 4, a = rad2deg(r_bal.Z(:,i)); b = rad2deg(s_bal.Z(:,i));
    else, a = r_bal.U; b = s_bal.U;
    end
    plot(r_bal.t, a, 'LineWidth', 1.5); plot(s_bal.t, b, '--', 'LineWidth', 1.2);
    ylabel(lbl{i});
end
xlabel('time (s)'); legend('MATLAB (dpend\_sim)', 'Simscape (DoublePendulum.slx)');

%% 6. Videos for the presentation (optional)
% dpend_animate(r_kf, p, 'video', fullfile('..', 'Media', 'double_balance_matlab.mp4'));
% dpend_simscape('video', S, p, [3 3], fullfile('..', 'Media', 'double_balance_simscape.mp4'));
