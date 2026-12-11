%% TRIAL 6 -- LQG: optimal estimation, and the guarantee you lose
%
% Trial 5 picked the observer speed by hand, trading convergence against noise.
% The Kalman filter makes that trade-off optimally once you say how big the
% disturbances and the sensor noise actually are:
%
%       process noise  w ~ N(0, W)   (wind, rail friction, model error)
%       sensor noise   v ~ N(0, V)   (encoder resolution)
%
% LQG = the trial-4 LQR gain + this Kalman filter, joined by the separation
% principle. It is the natural end point of the linear theory, and this trial
% also shows its most important caveat.
%
% THE CAVEAT. LQR state feedback has guaranteed margins: >= 60 deg phase, -6 dB
% to infinity gain (verified in trial 4). Those guarantees DO NOT SURVIVE the
% observer. Doyle's 1978 paper "Guaranteed margins for LQG regulators" has a
% famously short abstract: there are none. This trial measures the LQG loop's
% margins and shows how far they fall -- then recovers them with loop transfer
% recovery (LTR), which is the standard fix and costs noise performance.
%
% Produces: trial6_lqg.png
% Run time: under a minute.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 6: LQG and loop transfer recovery ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);
K = nominal_design_single(p);          % same gain as trial 4, recomputed

%% A. Noise model
% Process noise enters where the physics is uncertain: as a disturbance force
% on the cart, i.e. through B. Sensor noise sits on the two encoders.
sigma_f  = 0.30;              % N,   1 sigma disturbance force
sigma_x  = 2e-4;              % m,   position sensor
sigma_th = deg2rad(0.05);     % rad, angle sensor

G = B;                        % process noise enters through the input channel
W = sigma_f^2;
V = diag([sigma_x^2, sigma_th^2]);

fprintf('A. Noise model\n');
fprintf('   disturbance force : %.2f N rms\n', sigma_f);
fprintf('   position sensor   : %.2f mm rms\n', 1000*sigma_x);
fprintf('   angle sensor      : %.3f deg rms\n\n', rad2deg(sigma_th));

%% B. Kalman gain
[Lk, ok] = kalman_gain(A, G, C, W, V);
fprintf('B. Kalman filter\n');
fprintf('   estimator poles: %s\n', sprintf('%+.2f ', sort(real(eig(A - Lk*C)))));
fprintf('   (compare the hand-placed observer of trial 5: %s)\n\n', ...
    sprintf('%+.1f ', sort(real(eig(A - nominal_observer_single(p, K)*C)))));

%% C. Margins: LQR vs LQG
%
% For LQG the loop must be broken at the plant input with the ESTIMATOR in the
% loop. The controller is the dynamic system
%       xhat' = (A - B K - Lk C) xhat + Lk y ,   u = -K xhat
% so the loop transfer is  L(s) = K (sI - A + BK + LkC)^{-1} Lk C (sI - A)^{-1} B.
% Build that as one state-space system and reuse the same margin routine.
Ac = A - B*K - Lk*C;                       % controller dynamics
% Series connection: plant states then controller states
Aol = [A,          zeros(n);
       Lk*C,       Ac];
Bol = [B; zeros(n,1)];
Kol = [zeros(1,n), K];                     % u_loop = K*xhat

m_lqr = loop_margins(A, B, K);
m_lqg = loop_margins(Aol, Bol, Kol);

fprintf('C. Robustness at the plant input\n');
fprintf('   %-28s %10s %10s %8s\n', '', 'GM (dB)', 'PM (deg)', 'Smax');
fprintf('   %-28s %10.1f %10.1f %8.2f\n', 'LQR (full state feedback)', ...
    m_lqr.GM_dB, m_lqr.PM_deg, m_lqr.Smax);
fprintf('   %-28s %10.1f %10.1f %8.2f\n', 'LQG (with Kalman filter)', ...
    m_lqg.GM_dB, m_lqg.PM_deg, m_lqg.Smax);
fprintf('\n   The phase margin falls from %.0f deg to %.0f deg and the sensitivity\n', ...
    m_lqr.PM_deg, m_lqg.PM_deg);
fprintf('   peak rises from %.2f to %.2f. The LQR guarantee is gone -- not\n', m_lqr.Smax, m_lqg.Smax);
fprintf('   because the filter is badly designed, but because a guarantee proved\n');
fprintf('   for full state feedback simply does not extend to output feedback.\n');
fprintf('   This is Doyle (1978), reproduced on our own plant.\n\n');

%% D. Loop transfer recovery
%
% LTR: deliberately tell the filter there is more process noise entering through
% B than there really is. As that fictitious noise grows, the Kalman gain grows,
% the estimator stops filtering and starts trusting the measurements, and the
% LQG loop transfer approaches the LQR one -- recovering the margins.
%
% The price is exactly what trial 5 measured: a high-gain estimator passes
% sensor noise to the actuator. LTR buys robustness with noise performance.
fprintf('D. Loop transfer recovery (inflate the assumed process noise)\n');
fprintf('   %10s %10s %10s %8s %14s\n', 'q factor', 'GM (dB)', 'PM (deg)', 'Smax', 'RMS u (N)');

qs = [1 10 100 1e3 1e4];
dt = 1e-3; Tn = 20; nn = round(Tn/dt);
randn('seed', 11);
wn = sigma_f  * randn(nn+1,1);
vx = sigma_x  * randn(nn+1,1);
vt = sigma_th * randn(nn+1,1);

pm_q = zeros(size(qs)); rms_q = zeros(size(qs)); smax_q = zeros(size(qs));
for i = 1:numel(qs)
    [Lq, okq] = kalman_gain(A, G, C, W*qs(i), V);
    if ~okq
        fprintf('   %10.0e   (Riccati solver failed at this point -- skipped)\n', qs(i));
        pm_q(i) = NaN; smax_q(i) = NaN; rms_q(i) = NaN;
        continue;
    end
    Acq = A - B*K - Lq*C;
    Aolq = [A, zeros(n); Lq*C, Acq];
    mq = loop_margins(Aolq, Bol, Kol);
    pm_q(i) = mq.PM_deg; smax_q(i) = mq.Smax;

    % noise performance of the same design
    x = zeros(4,1); xh = zeros(4,1); Un = zeros(nn+1,1);
    for k = 1:nn
        u = -K*xh;
        y = C*x + [vx(k); vt(k)];
        x  = x  + dt*(A*x + B*(u + wn(k)));
        xh = xh + dt*(A*xh + B*u + Lq*(y - C*xh));
        Un(k+1) = u;
    end
    rms_q(i) = sqrt(mean(Un.^2));
    fprintf('   %10.0e %10.1f %10.1f %8.2f %14.4f   est. poles %s\n', ...
        qs(i), mq.GM_dB, mq.PM_deg, mq.Smax, rms_q(i), sprintf('%+.0f ', sort(real(eig(A - Lq*C)))));
end

fprintf('\n   As q grows the phase margin climbs back from %.0f deg toward the LQR\n', pm_q(1));
fprintf('   value of %.0f deg (reaching %.0f deg at q = %.0e), the sensitivity peak\n', ...
    m_lqr.PM_deg, pm_q(end), qs(end));
fprintf('   falls from %.2f to %.2f, and the RMS control effort grows %.0f-fold.\n', ...
    smax_q(1), smax_q(end), rms_q(end)/rms_q(1));
fprintf('   That is the whole LTR bargain in one table: margins bought with noise,\n');
fprintf('   and you choose where to stop.\n\n');
fprintf('   Worth noticing in the estimator poles: two of them race off to -infinity\n');
fprintf('   as q grows while two stay put near -4.5. Process noise is being injected\n');
fprintf('   through a single channel (G = B), so only the directions that channel\n');
fprintf('   excites get accelerated. Recovery here is therefore close but never\n');
fprintf('   exact -- a useful reminder that LTR is an asymptotic argument, not an\n');
fprintf('   identity.\n');


%% Plot
figure('Color','w','Position',[80 80 1050 720]);

subplot(2,2,1);
th = linspace(0, 2*pi, 200);
plot(-1 + cos(th), sin(th), 'r--', 'LineWidth', 1.3); hold on;
plot(real(m_lqr.L), imag(m_lqr.L), 'LineWidth', 1.7, 'Color', [0.1 0.18 0.35]);
plot(real(m_lqg.L), imag(m_lqg.L), 'LineWidth', 1.7, 'Color', [0.85 0.33 0.10]);
plot(-1, 0, 'r+', 'MarkerSize', 10, 'LineWidth', 2);
grid on; axis equal; xlim([-3 2]); ylim([-2.5 2.5]);
legend('unit circle at -1', 'LQR', 'LQG', 'Location', 'southwest');
xlabel('Re L'); ylabel('Im L'); title('LQG enters the circle; LQR never does');

subplot(2,2,2);
semilogx(qs, pm_q, 'o-', 'LineWidth', 1.8, 'Color', [0.1 0.18 0.35], ...
    'MarkerFaceColor', [0.1 0.18 0.35]); hold on;
semilogx([qs(1) qs(end)], [m_lqr.PM_deg m_lqr.PM_deg], 'r--', 'LineWidth', 1.4);
grid on; xlabel('assumed process-noise factor q'); ylabel('phase margin (deg)');
legend('LQG/LTR', 'LQR target', 'Location', 'southeast');
title('Loop transfer recovery');

subplot(2,2,3);
loglog(qs, rms_q, 'o-', 'LineWidth', 1.8, 'Color', [0.85 0.33 0.10], ...
    'MarkerFaceColor', [0.85 0.33 0.10]);
grid on; xlabel('assumed process-noise factor q'); ylabel('RMS control effort (N)');
title('What recovery costs in noise');

subplot(2,2,4);
plot(pm_q, rms_q, 'o-', 'LineWidth', 1.8, 'Color', [0 0.5 0.2], ...
    'MarkerFaceColor', [0 0.5 0.2]);
set(gca, 'YScale', 'log'); grid on;
xlabel('phase margin (deg)'); ylabel('RMS control effort (N)');
title('The actual design choice');

print(gcf, 'trial6_lqg.png', '-dpng', '-r120');
fprintf('\nSaved trial6_lqg.png\n');
fprintf('=== trial 6 complete ===\n');
