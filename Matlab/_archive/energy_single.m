function E = energy_single(z, p)
% ENERGY_SINGLE  Total mechanical energy T+V of the cart-pendulum system.
%   Used only as a validation tool: for the UNFORCED, UNDAMPED system
%   (u=0, b0=b1=0) this must be conserved to near machine precision along
%   any trajectory. Persistent drift (that does not shrink as the
%   integrator tolerance tightens) indicates a bug in the derived EOM,
%   not integration error -- this is exactly how the sign bug in the
%   double-pendulum model was caught.

    x = z(1); th = z(2); xd = z(3); thd = z(4); %#ok<NASGU>

    M_ = p.M; m = p.m; l = p.l; I = p.I; g = p.g;

    % CoM velocity of the pendulum: v_com = [xd + l*thd*cos(th); -l*thd*sin(th)]
    vcx = xd + l*thd*cos(th);
    vcy = -l*thd*sin(th);

    T = 0.5*M_*xd^2 + 0.5*m*(vcx^2 + vcy^2) + 0.5*I*thd^2;
    V = m*g*l*cos(th);

    E = T + V;
end
