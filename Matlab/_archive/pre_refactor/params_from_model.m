function p = params_from_model(A, B, C, b0, b1, g)
% PARAMS_FROM_MODEL  Build a plant parameter struct from the three inertial
% groups that the equations of motion actually depend on.
%
%   p = params_from_model(A, B, C, b0, b1)
%   p = params_from_model(A, B, C, b0, b1, g)
%
%     A = M + m          total moving mass                    kg
%     B = m*l            cart-pendulum coupling               kg*m
%     C = I + m*l^2      pendulum inertia about the PIVOT     kg*m^2
%     b0                 rail viscous damping                 N/(m/s)
%     b1                 pivot viscous damping                N*m/(rad/s)
%     g                  gravity, default 9.81                m/s^2
%
%   WHY THESE THREE AND NOT FIVE. Write the equations of motion out:
%
%     [ A        B cos(th) ] [xddot ]   [ -b0 xdot + B thdot^2 sin(th) + u ]
%     [ B cos(th)   C      ] [thddot] = [ -b1 thdot + g B sin(th)          ]
%
%   M, m, l and I never appear on their own -- only as A, B and C. Two plants
%   with the same three groups are the SAME plant as far as any controller can
%   tell. So identification has three inertial numbers to find, not four, and
%   there is no need to separate the cart mass from the rod mass at all.
%
%   HOW TO GET A, B, C
%
%   From the CAD, via the Multibody Model Report (it lists mass, centre of mass
%   and inertia for every body):
%       A = m_cart + m_pend
%       B = m_pend * l          l = distance from the revolute axis to the
%                                   pendulum's centre of mass
%       C = Izz_pend + m_pend*l^2   Izz about the pendulum's OWN centre of
%                                   mass, about the joint's rotation axis
%
%   Or by experiment, which also catches a wrong density, a wrong STEP scale
%   or a mis-set joint: see simscape_identify.m, kept in _archive/.
%
%   WHAT COMES BACK. A struct in the same shape as params_single, so every
%   function in this project accepts it. The individual M, m, l, I in it are
%   the EQUIVALENT POINT-MASS pendulum -- a bob of mass B^2/C on a massless
%   rod of length C/B. That reproduces A, B and C exactly, so the dynamics are
%   identical to your plant; the split just is not unique, and this is the
%   tidiest of the infinitely many that work. l = C/B is the classical
%   equivalent simple-pendulum length, so it is the honest one to quote.

    if nargin < 6 || isempty(g), g = 9.81; end
    if A <= 0 || B <= 0 || C <= 0
        error('params_from_model: A, B and C must all be positive');
    end

    l = C/B;                 % equivalent simple-pendulum length
    m = B/l;                 % = B^2/C
    if m >= A
        error(['params_from_model: the implied pendulum mass (%.3f kg) is not ' ...
               'less than the total (%.3f kg). Check the identification.'], m, A);
    end

    p = struct();
    p.M  = A - m;
    p.m  = m;
    p.l  = l;
    p.L  = l;                % the bob sits at the tip of the equivalent rod
    p.I  = 0;                % all of C is in m*l^2 for the equivalent pendulum
    p.g  = g;
    p.b0 = b0;
    p.b1 = b1;

    % Actuator and travel limits are properties of the RIG, not of the CAD, so
    % they carry over from the project unless you change them here.
    q = params_single();
    p.u_max = q.u_max;
    p.x_max = q.x_max;
    p.v_max = q.v_max;

    % keep the groups around: they are what everything actually depends on
    p.A = A; p.B = B; p.C = C;
end
