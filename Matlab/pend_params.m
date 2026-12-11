function p = pend_params(A, B, C, b0, b1)
% PEND_PARAMS  Plant parameters for the cart + pendulum.
%
%   p = pend_params                    nominal plant (CAD values, see below)
%   p = pend_params(A, B, C)           your plant, nominal damping
%   p = pend_params(A, B, C, b0, b1)   your plant, your damping
%
%   THREE INERTIAL NUMBERS, NOT FOUR. Written out, the equations of motion
%
%     [ A         B cos(th) ] [xdd ]   [ u - b0 xd + B thd^2 sin(th) ]
%     [ B cos(th) C         ] [thdd] = [ -b1 thd + g B sin(th)       ]
%
%   contain the masses, the pivot-to-COM distance and the rod inertia only
%   through
%
%     A = M + m          total moving mass                     kg
%     B = m l            cart-pendulum coupling                kg m
%     C = I + m l^2      pendulum inertia about the PIVOT      kg m^2
%
%   so two plants with the same A, B, C are the same plant to any controller.
%   pend_simscape('identify') measures exactly these three from the Simscape
%   model; that is the source of truth for the design.
%
%   th = 0 is UPRIGHT, th = pi hangs; x is the cart position, + along the rail.
%
%   NOMINAL VALUES come from the SolidWorks data file (cart 19.7 g, pendulum
%   11.6 g, COM 230 mm below the pivot) -- they are what the STEP geometry at
%   1000 kg/m^3 gives, placeholders until real masses are known.
%
%   LIMITS are properties of the rig, not of the CAD. There are no measured
%   numbers for them yet, so these are reasoned defaults for a ~30 g cart on a
%   ~1 m rail: 1 N is 3 g of acceleration, the rail allows +-0.45 m of travel,
%   and 1.5 m/s is a cap on cart speed. The current swing-up law peaks at
%   0.72 m/s, about half of it (the older law needed the full 1.5 m/s; see
%   README).
%
%   DAMPING is small but not zero: a frictionless model flatters a controller.
%   b0 = 0.01 N/(m/s) costs 1.5 % of the force limit at full speed; b1 = 1e-4
%   N m/(rad/s) lets a free swing decay over ~15 s. Both are set in the
%   Simscape joints by pend_simscape('plant'), so model and design agree.

    if nargin < 3
        A = 0.031292;       % kg       M + m
        B = 0.0026772;      % kg m     m l
        C = 8.1528e-4;      % kg m^2   I + m l^2
    end
    if nargin < 4 || isempty(b0), b0 = 0.01; end
    if nargin < 5 || isempty(b1), b1 = 1e-4; end

    if A <= 0 || B <= 0 || C <= 0 || A*C <= B^2
        error('pend_params: need A, B, C > 0 and A*C > B^2 (got %g, %g, %g)', A, B, C);
    end

    p.A  = A;
    p.B  = B;
    p.C  = C;
    p.b0 = b0;
    p.b1 = b1;
    p.g  = 9.80665;          % Simscape's default gravity

    p.u_max = 1.0;           % N     actuator force limit
    p.x_max = 0.45;          % m     rail travel, +-
    p.v_max = 1.5;           % m/s   cart speed limit

    % How the Simscape revolute reads the angle:  th = th_sign*th_s + th_offset.
    % Its zero is hanging (offset pi); the sign is measured by
    % pend_simscape('identify') -- a positive force turns the joint negative.
    p.th_sign   = -1;
    p.th_offset = pi;

    % For drawing only: a uniform rod pivoted at one end has C/B = 2L/3.
    p.L_draw = 1.5*C/B;
end
