function zdot = pend_model(z, u, p)
% PEND_MODEL  Nonlinear equations of motion of the cart + pendulum.
%
%   zdot = pend_model(z, u, p)
%
%   z = [x; th; xd; thd]   th = 0 upright, measured as in pend_params
%   u = force on the cart (N)
%   p = struct from pend_params
%
%   Lagrangian, no small-angle approximation:
%
%     [ A         B cos(th) ] [xdd ]   [ u - b0 xd + B thd^2 sin(th) ]
%     [ B cos(th) C         ] [thdd] = [ -b1 thd + g B sin(th)       ]
%
%   The 2x2 system is solved in closed form; its determinant A C - B^2 cos^2
%   is never below A C - B^2 > 0.

    th = z(2); xd = z(3); thd = z(4);
    s = sin(th); c = cos(th);

    r1 = u - p.b0*xd + p.B*thd^2*s;
    r2 = -p.b1*thd + p.g*p.B*s;
    det = p.A*p.C - (p.B*c)^2;

    zdot = [xd;
            thd;
            (p.C*r1 - p.B*c*r2)/det;
            (p.A*r2 - p.B*c*r1)/det];
end
