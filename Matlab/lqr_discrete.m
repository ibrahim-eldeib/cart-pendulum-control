function [K, Ad, Bd, P] = lqr_discrete(A, B, Q, R, Ts)
% LQR_DISCRETE  Discrete LQR for a continuous plant and cost (same as lqrd).
%
%   [K, Ad, Bd] = lqr_discrete(A, B, Q, R, Ts)
%
%   Minimises the CONTINUOUS cost  J = int( z'Qz + u'Ru ) dt  for a
%   controller that samples every Ts and holds u in between (zero-order
%   hold). The cost is discretised exactly (Van Loan), so the cross term
%   between state and held input is kept; then dlqr. This is what lqrd does;
%   it is written out here so the code also runs without the Control
%   System Toolbox's lqrd (e.g. GNU Octave, which only needs dlqr).
%
%   Used by dpend_design. Ad, Bd are the ZOH discretisation of (A, B).

    n = size(A, 1); m = size(B, 2);
    Aa = [A B; zeros(m, n + m)];               % augmented: input held
    Qa = blkdiag(Q, R);
    Phi = expm([-Aa', Qa; zeros(n + m), Aa]*Ts);
    F   = Phi(n+m+1:end, n+m+1:end);            % = expm(Aa Ts)
    W   = F'*Phi(1:n+m, n+m+1:end);             % discretised weights
    W   = (W + W')/2;

    Ad = F(1:n, 1:n);   Bd = F(1:n, n+1:end);
    Qd = W(1:n, 1:n);   Nd = W(1:n, n+1:end);   Rd = W(n+1:end, n+1:end);
    [K, P] = dlqr(Ad, Bd, Qd, Rd, Nd);
end
