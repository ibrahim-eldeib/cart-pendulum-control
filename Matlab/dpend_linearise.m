function [A, B] = dpend_linearise(p)
% DPEND_LINEARISE  Exact linearisation of dpend_model about upright.
%
%   [A, B] = dpend_linearise(p)      z = [x th1 th2 xd th1d th2d], u = force
%
%   At z = 0 the velocity-squared terms vanish and cos = 1, sin(th) = th, so
%       M0 qdd = G q - Dv qd + E u
%   with M0 the mass matrix at upright, G = diag(0, g B1, g B2) the gravity
%   stiffness, Dv the friction matrix and E = [1 0 0]'. Hence
%       A = [ 0  I ; M0\G  -M0\Dv ],   B = [ 0 ; M0\E ].

    M0 = [p.A  p.B1 p.B2;
          p.B1 p.C1 p.D;
          p.B2 p.D  p.C2];
    G  = diag([0, p.g*p.B1, p.g*p.B2]);
    Dv = [p.b0  0             0;
          0     p.b1 + p.b2  -p.b2;
          0    -p.b2          p.b2];
    E  = [1; 0; 0];

    A = [zeros(3), eye(3); M0\G, -M0\Dv];
    B = [zeros(3,1); M0\E];
end
