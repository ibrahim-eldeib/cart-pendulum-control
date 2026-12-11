function zdot = dpend_model(z, u, p)
% DPEND_MODEL  Nonlinear equations of motion of the cart + double pendulum.
%
%   zdot = dpend_model(z, u, p)
%
%   z = [x; th1; th2; xd; th1d; th2d]   absolute angles, 0 = upright
%   u = force on the cart (N),  p = struct from dpend_params
%
%   Lagrangian, no small-angle approximation:   M(q) qdd = f(q, qd, u)
%
%   [ A        B1 c1     B2 c2  ] [ xdd  ]   [ u - b0 xd + B1 th1d^2 s1 + B2 th2d^2 s2       ]
%   [ B1 c1    C1        D c12  ] [ th1dd] = [ g B1 s1 - D s12 th2d^2 - b1 th1d + b2 (th2d-th1d)]
%   [ B2 c2    D c12     C2     ] [ th2dd]   [ g B2 s2 + D s12 th1d^2 - b2 (th2d-th1d)        ]
%
%   ci = cos(thi), si = sin(thi), c12 = cos(th1-th2), s12 = sin(th1-th2).
%   With one link (B2 = C2 = D = 0) the first two rows are pend_model.

    th1 = z(2); th2 = z(3); xd = z(4); w1 = z(5); w2 = z(6);
    s1 = sin(th1); c1 = cos(th1); s2 = sin(th2); c2 = cos(th2);
    s12 = sin(th1 - th2); c12 = cos(th1 - th2);

    Mq = [p.A,      p.B1*c1,  p.B2*c2;
          p.B1*c1,  p.C1,     p.D*c12;
          p.B2*c2,  p.D*c12,  p.C2];
    f  = [u - p.b0*xd + p.B1*w1^2*s1 + p.B2*w2^2*s2;
          p.g*p.B1*s1 - p.D*s12*w2^2 - p.b1*w1 + p.b2*(w2 - w1);
          p.g*p.B2*s2 + p.D*s12*w1^2 - p.b2*(w2 - w1)];

    zdot = [xd; w1; w2; Mq\f];
end
