%% RUN_PENDULUM  Cart-pendulum: swing-up and balance, MATLAB and Simscape.
%
% Run it all, or section by section (Ctrl+Enter). Each step prints what it
% found. Steps 1-2 and 5 touch Simscape/Pendulum.slx; the original is kept
% as Pendulum_backup.slx the first time.

%% 0. Rig limits and joint damping (edit pend_params.m to change them)
p0 = pend_params;

%% 1. Set the Simscape joints, converters and solver from p0
pend_simscape('plant', p0);

%% 2. Measure the plant from the model itself (A, B, C and the angle sign)
p = pend_simscape('identify', p0);

%% 3. Design: LQR balance + energy swing-up, tuned on the measured plant
S = pend_design(p);

%% 4. MATLAB simulation and animation
r_sw  = pend_sim(S, p, 'swingup');
pend_animate(r_sw, p, 'title', 'Swing-up and balance (MATLAB)');

Sb = S; Sb.swingup = 0;
r_bal = pend_sim(Sb, p, 'balance', 20);
pend_animate(r_bal, p, 'title', 'Balance from 20 deg (MATLAB)');

%% 5. Install the controller in Pendulum.slx and run it there
pend_simscape('install', S, p);
s_sw = pend_simscape('run', S, p, 'swingup');

fprintf('               hand-off   peak|x|   peak|v|   final th   ok\n');
fprintf('  MATLAB       %6.3f s   %.3f m   %.3f m/s  %+6.2f deg   %d\n', ...
    r_sw.t_handoff, r_sw.peak_x, r_sw.peak_v, r_sw.final_th_deg, r_sw.ok);
fprintf('  Simscape     %6.3f s   %.3f m   %.3f m/s  %+6.2f deg   %d\n', ...
    s_sw.t_handoff, s_sw.peak_x, s_sw.peak_v, s_sw.final_th_deg, s_sw.ok);

figure('Name', 'MATLAB vs Simscape', 'Color', 'w');
lbl = {'x (m)', '\theta from upright (deg)', 'F (N)'};
for i = 1:3
    subplot(3, 1, i); hold on; grid on;
    if i == 1, a = r_sw.Z(:,1); b = s_sw.Z(:,1);
    elseif i == 2, a = rad2deg(unwrap(r_sw.Z(:,2))); b = rad2deg(unwrap(s_sw.Z(:,2)));
    else, a = r_sw.U; b = s_sw.U;
    end
    plot(r_sw.t, a, 'LineWidth', 1.5); plot(s_sw.t, b, '--', 'LineWidth', 1.2);
    ylabel(lbl{i});
end
xlabel('time (s)'); legend('MATLAB (pend\_sim)', 'Simscape (Pendulum.slx)');

pend_animate(s_sw, p, 'title', 'Swing-up and balance (Simscape run)');

%% Afterwards: open Pendulum.slx and press Run -- it loads S itself.
% Balance only:  S.swingup = 0;  then set the revolute joint's State Target
% to 180 +- a few deg (hanging is 0, upright is 180).
