function p = params_single()
% PARAMS_SINGLE  Physical parameters for the cart + single inverted pendulum.
%
%   Pendulum modeled as a uniform rigid rod of length L and mass m,
%   pivoted at the cart, with center of mass at l = L/2 and moment of
%   inertia about its own CoM I = (1/12)*m*L^2 (same convention used for
%   the double-pendulum links, for direct comparison between the two
%   projects).
%
%   th = 0 is UPRIGHT (unstable equilibrium); th = pi is hanging down.

    p.M  = 1.0;                 % cart mass (kg)
    p.m  = 0.3;                 % pendulum mass (kg)
    p.L  = 0.6;                 % pendulum length (m)
    p.l  = p.L/2;                % distance to CoM (m)
    p.I  = (1/12)*p.m*p.L^2;     % moment of inertia about CoM (kg m^2)
    p.g  = 9.81;                 % gravity (m/s^2)
    p.b0 = 0.05;                 % cart viscous friction (N s/m)
    p.b1 = 0.02;                 % pivot viscous friction (N m s/rad)

    % Physical/actuator constraints (kept "reasonable" -- see report):
    total_weight = (p.M + p.m)*p.g;      % ~12.75 N
    p.u_max = 6.0;                       % actuator force limit (N), ~0.47x weight
    p.x_max = 1.2;                       % cart rail travel limit (m), +-
    p.v_max = 1.0;                       % cart speed limit (m/s) -- a realistic
                                         % figure for a belt- or screw-driven
                                         % laboratory carriage. This is a hard
                                         % specification, not a nominal value:
                                         % trial 9 shows the swing-up sits
                                         % right at this boundary.
end
