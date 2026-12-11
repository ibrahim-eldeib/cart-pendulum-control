%% TRIAL 1 -- The plant, and the linear model we will design against
%
% Everything in this project is a linear design, so the first question is not
% "does the controller work" but "is the linear model an honest description of
% the plant, and over what range?"
%
% This trial:
%   A. states the nonlinear model and checks it is right (independent
%      re-derivation of the equations of motion + energy conservation);
%   B. linearizes about the upright equilibrium and reports A, B, C, D;
%   C. VALIDATES the linearization against the nonlinear plant -- not by
%      assertion, but by simulating both from the same initial condition and
%      measuring where they part company.
%
% C is the part worth reading. A linear model is only ever locally valid, and
% knowing the size of that neighbourhood is what tells you whether a linear
% controller designed here will survive on the real thing.
%
% Produces: trial1_linearization.png
% Run time: a few seconds.

clear; clc; close all;
setup_project();
p = params_single();

fprintf('=== TRIAL 1: model and linearization ===\n\n');

%% The plant
fprintf('Cart + single pendulum, one input (horizontal force on the cart).\n');
fprintf('  cart mass       M  = %.3f kg\n', p.M);
fprintf('  pendulum mass   m  = %.3f kg\n', p.m);
fprintf('  length          L  = %.3f m   (CoM at l = %.3f m)\n', p.L, p.l);
fprintf('  inertia (CoM)   I  = %.6f kg.m^2  = (1/12) m L^2\n', p.I);
fprintf('  friction        b0 = %.3f N/(m/s),  b1 = %.3f N.m/(rad/s)\n', p.b0, p.b1);
fprintf('  force limit     |u| <= %.2f N  (%.0f%% of the %.2f N system weight)\n\n', ...
    p.u_max, 100*p.u_max/((p.M+p.m)*p.g), (p.M+p.m)*p.g);
fprintf('Convention: theta is measured from the UPWARD vertical.\n');
fprintf('  theta = 0  is upright (the unstable equilibrium we stabilize)\n');
fprintf('  theta = pi is hanging (the stable rest state)\n\n');

%% A. Is the nonlinear model right?
%
% The equations of motion were transcribed by hand from a symbolic derivation,
% and transcription is exactly where a sign goes wrong without the simulation
% looking broken. Check it against a re-derivation that shares no algebra with
% the implementation: write the Lagrangian directly from the kinematics and
% form the Euler-Lagrange equations numerically.
%
%   (d2L/dqd dqd) qdd = dL/dq - (d2L/dqd dq) qd + Q
%
% Derivatives use COMPLEX-STEP differentiation, f'(x) ~ Im f(x+ih)/h, which
% has no subtractive cancellation. That detail matters: an ordinary finite
% difference of a second derivative loses so much precision that it reports a
% ~1e-2 "mismatch" which looks like a modelling error and is only round-off.
Lag = @(q, qd) 0.5*p.M*qd(1)^2 ...
             + 0.5*p.m*((qd(1) + p.l*cos(q(2))*qd(2))^2 + (p.l*sin(q(2))*qd(2))^2) ...
             + 0.5*p.I*qd(2)^2 ...
             - p.m*p.g*p.l*cos(q(2));
hc = 1e-20; d = 1e-5;

fprintf('A. Nonlinear model verification\n');
rand('seed', 7);
maxerr = 0;
for trial = 1:12
    q  = [4*rand-2;  2*pi*rand];
    qd = [4*rand-2;  6*rand-3];
    u  = 20*rand-10;
    Amat = zeros(2); Cmat = zeros(2); dLdq = zeros(2,1);
    for i = 1:2
        ei = zeros(2,1); ei(i) = 1;
        for j = 1:2
            ej = zeros(2,1); ej(j) = 1;
            Amat(i,j) = imag(Lag(q, qd + 1i*hc*ei + d*ej) - Lag(q, qd + 1i*hc*ei - d*ej))/(2*d*hc);
            Cmat(i,j) = imag(Lag(q + d*ej, qd + 1i*hc*ei) - Lag(q - d*ej, qd + 1i*hc*ei))/(2*d*hc);
        end
        dLdq(i) = imag(Lag(q + 1i*hc*ei, qd))/hc;
    end
    qdd_ref  = Amat \ (dLdq - Cmat*qd + [u - p.b0*qd(1); -p.b1*qd(2)]);
    zdot     = dynamics_single([q; qd], u, p);
    maxerr   = max(maxerr, norm(zdot(3:4) - qdd_ref)/max(1, norm(qdd_ref)));
end
fprintf('   independent re-derivation, max relative error: %.3e\n', maxerr);

pf = p; pf.b0 = 0; pf.b1 = 0;
z  = [0; deg2rad(150); 0; 0.4];
E0 = energy_single(z, pf);
for k = 1:10000, z = rk4_step(@dynamics_single, z, 0, 1e-3, pf); end
drift = 100*abs(energy_single(z,pf) - E0)/abs(E0);
fprintf('   energy conservation over 10 s (free, undamped): %.3e %% drift\n', drift);
if maxerr < 1e-8 && drift < 1e-5
    fprintf('   PASS -- the nonlinear model is trustworthy.\n\n');
else
    fprintf('   FAIL -- fix the model before designing anything.\n\n');
end

%% B. Linearize about the upright equilibrium
[A, B, C, D, info] = linear_model_single(p, 'both');

fprintf('B. Linear model about upright (x = 0, theta = 0, at rest, u = 0)\n');
fprintf('   states: x = [x; theta; xdot; thetadot],  input: u (N),  outputs: y = [x; theta]\n\n');
fprintf('   A =\n');
for i = 1:4
    fprintf('        %9.4f %9.4f %9.4f %9.4f\n', A(i,:));
end
fprintf('   B = [%.4f  %.4f  %.4f  %.4f]''\n\n', B);

fprintf('   Reading the structure: rows 1-2 are just xdot = xdot and thetadot =\n');
fprintf('   thetadot. The physics is in rows 3-4. A(4,2) = %.3f > 0 is the\n', A(4,2));
fprintf('   inverted pendulum itself: tip a little and gravity pushes you further,\n');
fprintf('   which is what makes the open loop unstable. B(3) and B(4) have\n');
fprintf('   OPPOSITE signs (%.3f vs %.3f) -- push the cart right and the pendulum\n', B(3), B(4));
fprintf('   tips left. That single fact is behind most of this project.\n\n');

%% C. How far does the linear model actually hold?
%
% Simulate the nonlinear plant and the linear model from the same initial tilt,
% with no input, and measure the angle discrepancy after a fixed time. Small
% tilt: they agree. Large tilt: the sin(theta) that the linear model replaced
% with theta starts to matter.
fprintf('C. Range of validity: nonlinear plant vs. linear model, no input\n');
fprintf('   %10s %14s %14s %12s\n', 'tilt (deg)', 'nonlin (deg)', 'linear (deg)', 'error (%)');

Tcheck = 0.30;                        % short enough that both stay bounded
dt     = 1e-4;
tilts  = [1 2 5 10 20 30];
errs   = zeros(size(tilts));
for i = 1:numel(tilts)
    th0 = deg2rad(tilts(i));
    zn  = [0; th0; 0; 0];             % nonlinear state
    zl  = [0; th0; 0; 0];             % linear state (deviation from equilibrium)
    for k = 1:round(Tcheck/dt)
        zn = rk4_step(@dynamics_single, zn, 0, dt, p);
        zl = zl + dt*(A*zl);          % same integrator order is not needed here;
                                      % the linear model is integrated finely
    end
    errs(i) = 100*abs(zn(2) - zl(2))/abs(zn(2));
    fprintf('   %10.1f %14.4f %14.4f %12.2f\n', ...
        tilts(i), rad2deg(zn(2)), rad2deg(zl(2)), errs(i));
end
fprintf('\n   The linear model is excellent to a few degrees and degrades smoothly.\n');
fprintf('   Everything designed in trials 2-7 is a LINEAR design and inherits this\n');
fprintf('   limitation; trial 8 tests those designs on the nonlinear plant to see\n');
fprintf('   how much of it survives.\n');

%% Plot
figure('Color','w','Position',[80 80 950 640]);

subplot(2,1,1);
th0 = deg2rad(10);
zn = [0; th0; 0; 0]; zl = [0; th0; 0; 0];
nst = round(1.0/dt);
tt = (0:nst)'*dt; Tn = zeros(nst+1,1); Tl = zeros(nst+1,1);
Tn(1) = th0; Tl(1) = th0;
for k = 1:nst
    zn = rk4_step(@dynamics_single, zn, 0, dt, p);
    zl = zl + dt*(A*zl);
    Tn(k+1) = zn(2); Tl(k+1) = zl(2);
end
plot(tt, rad2deg(Tn), 'b', 'LineWidth', 1.8); hold on;
plot(tt, rad2deg(Tl), 'r--', 'LineWidth', 1.5);
grid on; xlabel('time (s)'); ylabel('\theta (deg)');
legend('nonlinear plant', 'linear model', 'Location', 'northwest');
title('Falling from 10\circ with no input: the linear model tracks, then drifts');

subplot(2,1,2);
semilogy(tilts, max(errs, 1e-3), 'o-', 'Color', [0.1 0.18 0.35], ...
    'LineWidth', 1.8, 'MarkerFaceColor', [0.1 0.18 0.35]);
grid on; xlabel('initial tilt (deg)'); ylabel('angle error after 0.3 s (%)');
title('How the linearization degrades with amplitude');

print(gcf, 'trial1_linearization.png', '-dpng', '-r120');
fprintf('\nSaved trial1_linearization.png\n');
fprintf('=== trial 1 complete ===\n');
