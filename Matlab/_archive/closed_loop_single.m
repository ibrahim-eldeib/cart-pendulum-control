function zdot = closed_loop_single(~, z, K, p)
% CLOSED_LOOP_SINGLE  RHS for ode45: LQR state feedback u=-Kz with
%   actuator saturation, applied to the true nonlinear plant.
    u = -K*z;
    u = max(min(u, p.u_max), -p.u_max);   % actuator saturation
    zdot = dynamics_single(z, u, p);
end
