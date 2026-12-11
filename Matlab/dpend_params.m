function p = dpend_params(g6, damp)
% DPEND_PARAMS  Plant parameters for the cart + DOUBLE pendulum.
%
%   p = dpend_params                 nominal plant (CAD values, see below)
%   p = dpend_params(g6)             your plant: g6 = [A B1 B2 C1 C2 D]
%   p = dpend_params(g6, damp)       ... and damp = [b0 b1 b2]
%
%   SIX INERTIAL NUMBERS. With x the cart position and th1, th2 the ABSOLUTE
%   angles of the two links from the upward vertical (0 = upright), the
%   equations of motion (dpend_model) contain the masses, lengths and
%   inertias only through
%
%     A  = M + m1 + m2              total moving mass                kg
%     B1 = m1 l1 + m2 L1            coupling cart <-> link 1          kg m
%     B2 = m2 l2                    coupling cart <-> link 2          kg m
%     C1 = I1 + m1 l1^2 + m2 L1^2   link 1 inertia about its pivot    kg m^2
%     C2 = I2 + m2 l2^2             link 2 inertia about its pivot    kg m^2
%     D  = m2 L1 l2                 coupling link 1 <-> link 2        kg m^2
%
%   l1, l2 are pivot-to-centre-of-mass distances, L1 the distance between the
%   two pivots of link 1, I1, I2 inertias about the centres of mass. This is
%   the same idea as pend_params (three numbers there, six here), and
%   dpend_simscape('identify') measures exactly these six from the model.
%
%   NOMINAL VALUES. Link 2 is a second copy of the single pendulum's rod
%   (Pen.STEP: 11.6 g, COM 230 mm from its pivot, I = 1.99e-4 kg m^2), hinged
%   at the far end of link 1, L1 = 359.7 mm from the first pivot (the rod's
%   extent in Pen.STEP less the 10 mm pivot boss). Cart 19.7 g. All at the
%   1000 kg/m^3 placeholder density, as for the single pendulum.
%
%   LIMITS AND DAMPING are the single pendulum's (pend_params), so the two
%   systems are compared on the same rig: u_max 1 N, x_max 0.45 m,
%   v_max 1.5 m/s, rail b0 = 0.01 N/(m/s), each hinge 1e-4 N m/(rad/s).
%   The second hinge's friction acts on the RELATIVE angle th2 - th1.

    if nargin < 1 || isempty(g6)
        M  = 0.019664;                   % kg     cart
        m1 = 0.011628; m2 = 0.011628;    % kg     links
        l1 = 0.230239; l2 = 0.230239;    % m      pivot -> COM
        I1 = 1.9890e-4; I2 = 1.9890e-4;  % kg m^2 about COM
        L1 = 0.35968;                    % m      pivot -> second hinge
        g6 = [M + m1 + m2, m1*l1 + m2*L1, m2*l2, ...
              I1 + m1*l1^2 + m2*L1^2, I2 + m2*l2^2, m2*L1*l2];
        p.L1 = L1;
    else
        p.L1 = NaN;
    end

    q = pend_params;                     % the rig: limits, gravity, damping
    if nargin < 2 || isempty(damp), damp = [q.b0 q.b1 q.b1]; end

    p.A  = g6(1); p.B1 = g6(2); p.B2 = g6(3);
    p.C1 = g6(4); p.C2 = g6(5); p.D  = g6(6);
    p.b0 = damp(1); p.b1 = damp(2); p.b2 = damp(3);
    p.g  = q.g;

    if any(g6 <= 0) || any(eig(mass_matrix(p, 0, 0)) <= 0)
        error('dpend_params: the mass matrix must be positive definite');
    end

    p.u_max = q.u_max;  p.x_max = q.x_max;  p.v_max = q.v_max;

    % How the Simscape joints read the angles (set by dpend_simscape('identify')):
    %   th1 = th_sign*q1 + pi              (q1: revolute 1, zero = hanging)
    %   th2 = th1 + th2_sign*q2            (q2: revolute 2, relative, zero = straight)
    p.th_sign  = q.th_sign;
    p.th_offset = q.th_offset;
    p.th2_sign = q.th_sign;

    % For drawing only: link lengths
    if isnan(p.L1), p.L1 = p.D/p.B2; end % D/B2 = L1 exactly
    p.L2_draw = 1.5*p.C2/p.B2;
end

function Mq = mass_matrix(p, th1, th2)
    Mq = [p.A,           p.B1*cos(th1),        p.B2*cos(th2);
          p.B1*cos(th1), p.C1,                 p.D*cos(th1 - th2);
          p.B2*cos(th2), p.D*cos(th1 - th2),   p.C2];
end
