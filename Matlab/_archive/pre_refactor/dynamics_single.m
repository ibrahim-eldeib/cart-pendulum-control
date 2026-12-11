function zdot = dynamics_single(z, u, p)
% DYNAMICS_SINGLE  Nonlinear equations of motion, cart + single pendulum.
%
%   z = [x; th; xdot; thdot]     (th = 0 is UPRIGHT)
%   u = horizontal force applied to the cart (N)
%   p = parameter struct from params_single()
%
%   Derived via Lagrangian mechanics (see derivation/derive_single.py):
%
%     M(q) * qddot = rhs(q, qdot, u)
%
%     M = [ M+m           l*m*cos(th) ;
%           l*m*cos(th)   I + l^2*m  ]
%
%     rhs = [ -b0*xdot + l*m*thdot^2*sin(th) + u ;
%             -b1*thdot + g*l*m*sin(th)          ]
%
%   qddot = M \ rhs   (numeric 2x2 solve at every call -- fast, exact,
%   no small-angle approximation).

    x  = z(1); th = z(2); xd = z(3); thd = z(4); %#ok<NASGU> (x unused in dynamics)

    M_ = p.M; m = p.m; l = p.l; I = p.I; g = p.g; b0 = p.b0; b1 = p.b1;

    Mmat = [ M_+m,          l*m*cos(th) ;
             l*m*cos(th),   I + l^2*m  ];

    rhs = [ -b0*xd + l*m*thd^2*sin(th) + u ;
            -b1*thd + g*l*m*sin(th) ];

    qdd = Mmat \ rhs;   % [xddot; thddot]

    zdot = [xd; thd; qdd(1); qdd(2)];
end
