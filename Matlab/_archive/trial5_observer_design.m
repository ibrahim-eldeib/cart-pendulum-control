%% TRIAL 5 -- State estimation: the Luenberger observer
%
% Trials 3 and 4 assumed all four states were available. On a real rig two of
% them are not: encoders give cart position and pendulum angle, but the two
% velocities have to be reconstructed. (Differentiating an encoder signal is
% possible but amplifies noise badly, which is exactly what an observer avoids.)
%
%       xhat' = A xhat + B u + L (y - C xhat)
%
% This trial:
%   A. designs L by placing the estimation-error poles;
%   B. verifies the SEPARATION PRINCIPLE numerically -- the poles of the
%      combined controller+observer system are exactly the union of the
%      controller poles and the observer poles, so the two designs really can
%      be done independently;
%   C. runs output feedback from a wrong initial estimate;
%   D. shows the cost of a fast observer: it passes sensor noise straight
%      through to the force command. That tension is what trial 6 resolves
%      properly with a Kalman filter.
%
% Produces: trial5_observer.png
% Run time: seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 5: Luenberger observer ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');   % y = [x; theta]
n = size(A,1);
K = nominal_design_single(p);                    % same gain as trial 4, recomputed

fprintf('Measured outputs: y = [x; theta]   (rank(obsv) = %d/%d)\n', rank(obsv(A,C)), n);
fprintf('Controller poles: %s\n\n', sprintf('%+.2f ', sort(real(eig(A - B*K)))));

%% A. Design the observer
% Rule of thumb: estimation error should decay several times faster than the
% controller dynamics, so the controller sees an essentially correct state.
% Faster is not free -- see part D.
ctrl_speed = max(abs(real(eig(A - B*K))));
obs_poles  = [-3, -3.5, -4, -4.5] * ctrl_speed;   % ~3-4x the controller
L = place(A', C', obs_poles)';

fprintf('A. Observer gain (poles placed at %s)\n', sprintf('%+.1f ', obs_poles));
fprintf('   L =\n');
for i = 1:n
    fprintf('       %9.3f %9.3f\n', L(i,:));
end
fprintf('   estimation-error poles: %s\n\n', sprintf('%+.2f ', sort(real(eig(A - L*C)))));

%% B. Separation principle
% Combined state [x; e] with e = x - xhat evolves as
%       [x']   [A - BK      BK   ] [x]
%       [e'] = [   0     A - LC  ] [e]
% which is block upper triangular, so its eigenvalues are exactly the union.
Acomb = [A - B*K,       B*K;
         zeros(n,n),    A - L*C];
lam_comb = sort(real(eig(Acomb)));
lam_union = sort(real([eig(A - B*K); eig(A - L*C)]));

fprintf('B. Separation principle\n');
fprintf('   combined system poles : %s\n', sprintf('%+.3f ', lam_comb));
fprintf('   controller + observer : %s\n', sprintf('%+.3f ', lam_union));
sep_err = max(abs(lam_comb - lam_union));
fprintf('   max difference: %.2e  -> %s\n\n', sep_err, ...
    pick(sep_err < 1e-8, 'PASS: the designs are genuinely independent', 'FAIL'));

%% C. Output feedback from a wrong initial estimate
% True state starts tilted 5 deg; the observer starts believing everything is
% zero. The controller acts on the estimate throughout.
dt = 1e-4; T = 6; nst = round(T/dt); t = (0:nst)'*dt;
x   = [0; deg2rad(5); 0; 0];
xh  = zeros(4,1);
X = zeros(nst+1,4); Xh = zeros(nst+1,4); U = zeros(nst+1,1);
X(1,:) = x'; Xh(1,:) = xh';
for k = 1:nst
    u  = -K*xh;                       % control uses the ESTIMATE
    y  = C*x;
    x  = x  + dt*(A*x + B*u);
    xh = xh + dt*(A*xh + B*u + L*(y - C*xh));
    X(k+1,:) = x'; Xh(k+1,:) = xh'; U(k+1) = u;
end
err = X - Xh;
i50 = round(0.5/dt) + 1;

fprintf('C. Output feedback from a wrong initial estimate\n');
fprintf('   initial estimate error: %.2f deg on angle, %.2f rad/s on rate\n', ...
    rad2deg(err(1,2)), err(1,4));
fprintf('   after 0.5 s: %.4f deg, %.4f rad/s\n', rad2deg(err(i50,2)), err(i50,4));
fprintf('   settles to the upright with peak force %.2f N (limit %.1f N)\n', ...
    max(abs(U)), p.u_max);

% That peak exceeds the actuator limit, and the reason is the estimate, not the
% controller: for the first instants the observer believes the pendulum is
% upright when it is tilted 5 deg, so the controller does the wrong thing and
% then has to undo it. On a real rig you would never start an observer blind --
% the first measurement already tells you two of the four states. Initializing
% xhat = [x_meas; theta_meas; 0; 0] costs nothing and removes most of the spike.
xw  = [0; deg2rad(5); 0; 0];
xhw = [C*xw; 0; 0];                      % seeded from the first measurement
Uw = zeros(nst+1,1);
for k = 1:nst
    u = -K*xhw;
    y = C*xw;
    xw  = xw  + dt*(A*xw + B*u);
    xhw = xhw + dt*(A*xhw + B*u + L*(y - C*xhw));
    Uw(k+1) = u;
end
fprintf('   seeding the observer from the first measurement instead:\n');
fprintf('     peak force %.2f N -> %.2f N (%.0f%% lower), inside the limit: %s\n\n', ...
    max(abs(U)), max(abs(Uw)), 100*(1 - max(abs(Uw))/max(abs(U))), ...
    pick(max(abs(Uw)) <= p.u_max, 'yes', 'no'));

%% D. The price of a fast observer: noise
% Feed the same loop with realistic encoder noise and measure how much of it
% reaches the force command. Sweep the observer speed factor.
fprintf('D. Sensor noise through the observer (encoder noise on both outputs)\n');
sigma_x  = 2e-4;              % m,   ~0.2 mm position quantisation/noise
sigma_th = deg2rad(0.05);     % rad, ~0.05 deg angle noise
fprintf('   noise: %.1f mm on x, %.3f deg on theta (1 sigma)\n', 1000*sigma_x, rad2deg(sigma_th));
fprintf('   %12s %14s %16s\n', 'obs. speed', 'RMS u (N)', 'peak |u| (N)');

Tn = 4; nn = round(Tn/dt);
speeds = [1 3 10 30];
rms_u = zeros(size(speeds));
Ustore = cell(size(speeds));
randn('seed', 3);
noise_x  = sigma_x  * randn(nn+1,1);
noise_th = sigma_th * randn(nn+1,1);
for s = 1:numel(speeds)
    Ls = place(A', C', [-3, -3.5, -4, -4.5]*ctrl_speed*speeds(s)/3)';
    x = zeros(4,1); xh = zeros(4,1); Un = zeros(nn+1,1);
    for k = 1:nn
        u = -K*xh;
        y = C*x + [noise_x(k); noise_th(k)];
        x  = x  + dt*(A*x + B*u);
        xh = xh + dt*(A*xh + B*u + Ls*(y - C*xh));
        Un(k+1) = u;
    end
    rms_u(s) = sqrt(mean(Un.^2)); Ustore{s} = Un;
    fprintf('   %12.0fx %14.4f %16.3f\n', speeds(s), rms_u(s), max(abs(Un)));
end
fprintf('\n   A faster observer converges sooner but hands more sensor noise to the\n');
fprintf('   actuator: %.0fx faster multiplies the RMS force by %.1f. Picking the\n', ...
    speeds(end)/speeds(1), rms_u(end)/rms_u(1));
fprintf('   observer speed is therefore a noise-versus-speed trade-off made by\n');
fprintf('   hand here -- which is precisely the trade-off the Kalman filter in\n');
fprintf('   trial 6 makes optimally, given the noise statistics.\n');


%% Plot
figure('Color','w','Position',[80 80 1050 720]);

subplot(2,2,1);
plot(t, rad2deg(X(:,2)), 'b', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(Xh(:,2)), 'r--', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('\theta (deg)'); xlim([0 3]);
legend('true', 'estimate'); title('Angle: true vs. estimated');

subplot(2,2,2);
plot(t, X(:,4), 'b', 'LineWidth', 1.8); hold on;
plot(t, Xh(:,4), 'r--', 'LineWidth', 1.4);
grid on; xlabel('time (s)'); ylabel('d\theta/dt (rad/s)'); xlim([0 1]);
legend('true', 'estimate'); title('Angular rate: never measured, only estimated');

subplot(2,2,3);
semilogy(t, max(abs(err(:,2)), 1e-12), 'LineWidth', 1.6, 'Color', [0.1 0.18 0.35]); hold on;
semilogy(t, max(abs(err(:,4)), 1e-12), 'LineWidth', 1.6, 'Color', [0.85 0.33 0.10]);
grid on; xlabel('time (s)'); ylabel('|estimation error|'); xlim([0 1.5]);
legend('angle (rad)', 'rate (rad/s)'); title('Estimation error decays at the observer poles');

subplot(2,2,4);
tn = (0:nn)'*dt;
plot(tn, Ustore{1}, 'LineWidth', 1.2, 'Color', [0.1 0.18 0.35]); hold on;
plot(tn, Ustore{end}, 'LineWidth', 1.0, 'Color', [0.85 0.33 0.10]);
grid on; xlabel('time (s)'); ylabel('u (N)'); xlim([1 2]);
legend(sprintf('observer x%g', speeds(1)), sprintf('observer x%g', speeds(end)));
title('Sensor noise reaching the actuator');

print(gcf, 'trial5_observer.png', '-dpng', '-r120');
fprintf('\nSaved trial5_observer.png\n');
fprintf('=== trial 5 complete ===\n');
