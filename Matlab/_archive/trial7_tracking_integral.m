%% TRIAL 7 -- Reference tracking: moving the cart without dropping the pendulum
%
% So far the job has been regulation: hold everything at zero. Now the cart has
% to go somewhere and stay there, while the pendulum stays up.
%
% Three designs, each fixing a flaw in the one before:
%   A. State feedback on the error, u = -K(x - r). Works nominally, but any
%      steady disturbance or model error leaves a permanent position offset --
%      there is nothing in the loop that remembers a persistent error.
%   B. Integral action: augment the state with the integral of the position
%      error and design the LQR on the augmented plant. Steady-state error goes
%      to zero for constant disturbances AND constant model error, because the
%      integrator keeps pushing until the error is gone.
%   C. The limit nobody can design away: the right-half-plane zero from trial 2
%      forces the cart to move the WRONG WAY before it moves the right way, and
%      demanding more speed makes the undershoot deeper. This trial measures
%      that trade-off explicitly.
%
% Produces: trial7_tracking.png
% Run time: seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 7: reference tracking ===\n\n');

[A, B, C, D] = linear_model_single(p, 'both');
n = size(A,1);
[K, Qb, Rb] = nominal_design_single(p);   % same gain as trial 4, recomputed

xref  = 0.20;                       % move the cart 20 cm
d_force = 0.5;                      % N, constant disturbance (a slope, a cable pull)
dt = 1e-4; T = 12; nst = round(T/dt); t = (0:nst)'*dt;

%% A. Plain state feedback on the error
xr = [xref; 0; 0; 0];
x = zeros(4,1);  Xa = zeros(nst+1,4);
for k = 1:nst
    u = -K*(x - xr);
    x = x + dt*(A*x + B*(u + d_force));       % disturbance acts on the plant
    Xa(k+1,:) = x';
end
err_a = Xa(end,1) - xref;

fprintf('A. State feedback, u = -K(x - r), with a %.1f N constant disturbance\n', d_force);
fprintf('   final cart position: %.4f m  (target %.2f m)\n', Xa(end,1), xref);
fprintf('   steady-state error : %+.1f mm  <- does not go away\n\n', 1000*err_a);

%% B. Integral action
%
% Augment:  xi' = x_cart - r    ->    xa = [x; xi]
%   Aa = [A  0 ; Cx  0],  Ba = [B; 0]
% and weight the new state in the LQR cost. The integrator adds a pole at the
% origin in the loop, which is exactly what kills a constant error.
Cx = [1 0 0 0];
Aa = [A, zeros(n,1); Cx, 0];
Ba = [B; 0];

Qa = blkdiag(Qb, 60);              % the last entry weights the integral state
Ra = Rb*10;                        % same effort weighting as the nominal design
Ka = lqr(Aa, Ba, Qa, Ra);
Kx = Ka(1:n); Ki = Ka(end);

fprintf('B. Integral action (augmented state [x; integral of position error])\n');
fprintf('   Kx = [%s],  Ki = %.3f\n', sprintf('%.2f ', Kx), Ki);
fprintf('   augmented closed-loop poles: %s\n', sprintf('%+.2f ', sort(real(eig(Aa - Ba*Ka)))));

x = zeros(4,1); xi = 0; Xb = zeros(nst+1,4); Ub = zeros(nst+1,1);
for k = 1:nst
    u  = -Kx*x - Ki*xi;
    xi = xi + dt*(Cx*x - xref);
    x  = x  + dt*(A*x + B*(u + d_force));
    Xb(k+1,:) = x'; Ub(k+1) = u;
end
err_b = Xb(end,1) - xref;
fprintf('   final cart position: %.4f m\n', Xb(end,1));
fprintf('   steady-state error : %+.3f mm  <- driven to zero\n', 1000*err_b);
fprintf('   peak force %.2f N (limit %.1f N)\n\n', max(abs(Ub)), p.u_max);

%% B2. The same, but with the model wrong
%
% Integral action does not only reject disturbances -- it also absorbs steady
% model error. Give the controller a plant whose pendulum is 15% lighter than
% the one it is actually driving, and compare.
p_true = p; p_true.m = 1.15*p.m; p_true.I = (1/12)*p_true.m*p_true.L^2;
[At, Bt] = linear_model_single(p_true, 'both');

x = zeros(4,1); Xc = zeros(nst+1,4);
for k = 1:nst
    u = -K*(x - xr);
    x = x + dt*(At*x + Bt*(u + d_force));     % TRUE plant differs from design
    Xc(k+1,:) = x';
end
x = zeros(4,1); xi = 0; Xd_ = zeros(nst+1,4);
for k = 1:nst
    u  = -Kx*x - Ki*xi;
    xi = xi + dt*(Cx*x - xref);
    x  = x  + dt*(At*x + Bt*(u + d_force));
    Xd_(k+1,:) = x';
end
fprintf('B2. With the pendulum 15%% heavier than the design model:\n');
fprintf('    without integral action: final %.4f m (error %+.1f mm)\n', Xc(end,1), 1000*(Xc(end,1)-xref));
fprintf('    with    integral action: final %.4f m (error %+.3f mm)\n\n', Xd_(end,1), 1000*(Xd_(end,1)-xref));

%% C. The non-minimum-phase limit
%
% Push the tracking bandwidth up by scaling the integral-augmented design, and
% watch the undershoot deepen. This is not a tuning artefact: a RHP zero at z
% imposes a hard trade-off between how fast the response can be and how far it
% must first go the wrong way.
fprintf('C. Undershoot vs. speed (the right-half-plane zero at +4.68 rad/s)\n');
fprintf('   %12s %14s %16s %14s\n', 'R factor', 'rise time (s)', 'undershoot (mm)', 'peak u (N)');

rf = [30 10 3 1 0.3];
undershoot = zeros(size(rf)); trise = zeros(size(rf)); peaku = zeros(size(rf));
Xstore = cell(size(rf));
for i = 1:numel(rf)
    Kai = lqr(Aa, Ba, Qa, Rb*rf(i));
    Kxi = Kai(1:n); Kii = Kai(end);
    x = zeros(4,1); xi = 0; Xi = zeros(nst+1,1); Ui = zeros(nst+1,1);
    for k = 1:nst
        u  = -Kxi*x - Kii*xi;
        xi = xi + dt*(Cx*x - xref);
        x  = x  + dt*(A*x + B*u);            % no disturbance here: shape only
        Xi(k+1) = x(1); Ui(k+1) = u;
    end
    undershoot(i) = 1000*min(Xi);
    ir = find(Xi >= 0.9*xref, 1, 'first');
    if isempty(ir), trise(i) = NaN; else, trise(i) = t(ir); end
    peaku(i) = max(abs(Ui));
    Xstore{i} = Xi;
    fprintf('   %12.1f %14.2f %16.2f %14.2f\n', rf(i), trise(i), undershoot(i), peaku(i));
end
fprintf('\n   Faster tracking costs deeper undershoot, every time. No choice of\n');
fprintf('   weights removes it -- the zero belongs to the plant, not the design.\n');
fprintf('   To move the cart forward the controller must first pull it back to\n');
fprintf('   tip the pendulum into the direction of travel; the pendulum then\n');
fprintf('   pulls the cart along. This is the fundamental limit of the machine.\n');

%% Plot
figure('Color','w','Position',[80 80 1050 720]);

subplot(2,2,1);
plot(t, Xa(:,1), 'LineWidth', 1.7, 'Color', [0.85 0.33 0.10]); hold on;
plot(t, Xb(:,1), 'LineWidth', 1.7, 'Color', [0.1 0.18 0.35]);
plot([0 T], [xref xref], 'k:', 'LineWidth', 1.2);
grid on; xlabel('time (s)'); ylabel('cart x (m)'); xlim([0 8]);
legend('state feedback', 'with integral action', 'target', 'Location', 'southeast');
title(sprintf('Tracking with a %.1f N disturbance', d_force));

subplot(2,2,2);
plot(t, 1000*(Xc(:,1)-xref), 'LineWidth', 1.7, 'Color', [0.85 0.33 0.10]); hold on;
plot(t, 1000*(Xd_(:,1)-xref), 'LineWidth', 1.7, 'Color', [0.1 0.18 0.35]);
plot([0 T], [0 0], 'k:');
grid on; xlabel('time (s)'); ylabel('position error (mm)'); xlim([0 8]);
legend('state feedback', 'with integral action');
title('With a 15% model error too');

subplot(2,2,3); hold on;
cols = lines(numel(rf));
for i = 1:numel(rf)
    plot(t, Xstore{i}, 'LineWidth', 1.5, 'Color', cols(i,:));
end
plot([0 T], [0 0], 'k:');
grid on; xlabel('time (s)'); ylabel('cart x (m)'); xlim([0 3]);
legend(arrayfun(@(r) sprintf('R x %g', r), rf, 'UniformOutput', false), 'Location', 'southeast');
title('Faster tracking, deeper undershoot');

subplot(2,2,4);
plot(trise, abs(undershoot), 'o-', 'LineWidth', 1.8, 'Color', [0 0.5 0.2], ...
    'MarkerFaceColor', [0 0.5 0.2]);
grid on; xlabel('rise time (s)'); ylabel('|undershoot| (mm)');
title('The hard trade-off imposed by the RHP zero');

print(gcf, 'trial7_tracking.png', '-dpng', '-r120');
fprintf('\nSaved trial7_tracking.png\n');
fprintf('=== trial 7 complete ===\n');
