function Z = sim_openloop(f, t, u, z0, p, nsub)
% SIM_OPENLOOP  Simulate a plant with a prescribed input sequence.
%
%   f    : dynamics handle, f(z,u,p)
%   t    : n x 1 time vector (the log grid)
%   u    : n x 1 input, held constant across each interval
%   z0   : initial state
%   p    : parameter struct
%   nsub : optional sub-steps per interval (default 10), so the integration
%          error stays well below whatever the caller is trying to measure
%
%   Returns Z, n x numel(z0), sampled on t.

    if nargin < 6 || isempty(nsub), nsub = 10; end
    n = numel(t);
    Z = zeros(n, numel(z0));
    z = z0(:);
    Z(1,:) = z';
    for k = 1:n-1
        h = (t(k+1) - t(k))/nsub;
        for j = 1:nsub
            z = rk4_step(f, z, u(k), h, p);
        end
        Z(k+1,:) = z';
    end
end
