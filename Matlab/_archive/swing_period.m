function [T, sigma, w_n] = swing_period(t, th)
% SWING_PERIOD  Period and decay rate of a free pendulum swing.
%
%   [T, sigma, w_n] = swing_period(t, th)
%
%   t   time vector, uniformly spaced      s
%   th  angle about the hanging rest position, any sign convention, any offset
%
%   T      full period of the damped oscillation      s
%   sigma  decay rate of the amplitude envelope       1/s   (envelope ~ e^-sigma t)
%   w_n    undamped natural frequency                 rad/s
%
%   The period comes from ZERO CROSSINGS, not from peaks: crossings are where
%   the signal moves fastest, so their timing is least sensitive to noise and
%   to the sample rate, and a straight-line fit of crossing time against
%   crossing index averages every crossing in the record instead of trusting
%   the first and last.
%
%   Keep the release angle small (about 5 deg). A pendulum is only isochronous
%   in the small-angle limit; at 30 deg the true period is already 1.7% longer
%   than the linear one, which would land straight in the identified inertia.

    t = t(:); th = th(:);
    th = th - mean(th);

    s = sign(th); s(s == 0) = 1;
    ix = find(diff(s) ~= 0);
    if numel(ix) < 3
        error(['swing_period: fewer than two zero crossings in the record. ' ...
               'Simulate longer, or check the cart is really held still.']);
    end

    tc = t(ix) + (t(ix+1)-t(ix)).*(-th(ix))./(th(ix+1)-th(ix));
    k  = (1:numel(tc))';
    P  = [k, ones(size(k))] \ tc;
    T_half = P(1);
    w_d = pi/T_half;

    % envelope decay from the peak magnitude in each half cycle
    na = numel(ix)-1;
    env_t = zeros(na,1); env_a = zeros(na,1);
    for i = 1:na
        seg = ix(i):ix(i+1);
        [a, j] = max(abs(th(seg)));
        env_a(i) = a; env_t(i) = t(seg(j));
    end
    good = env_a > 0;
    if sum(good) >= 2 && (max(env_a) - min(env_a)) > 1e-9*max(env_a)
        Q = [env_t(good), ones(sum(good),1)] \ log(env_a(good));
        sigma = max(-Q(1), 0);
    else
        sigma = 0;
    end

    w_n = sqrt(w_d^2 + sigma^2);
    T   = 2*T_half;
end
