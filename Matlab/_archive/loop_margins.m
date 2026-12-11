function m = loop_margins(A, B, K, w)
% LOOP_MARGINS  Gain and phase margin of a state-feedback loop, measured at
%   the PLANT INPUT (the loop is broken between the controller and the force
%   command, which is where a real actuator's gain error and delay live).
%
%   Loop transfer:  L(s) = K (sI - A)^{-1} B      [SISO here: one input]
%
%   m.GM_dB     gain margin in dB (Inf if |L| never reaches 1 while phase is
%               at -180 deg from above)
%   m.PM_deg    phase margin in degrees
%   m.wc        gain crossover frequency (rad/s)
%   m.wpi       phase crossover frequency (rad/s), NaN if none
%   m.Smax      peak sensitivity |S| = |1/(1+L)|, the single best scalar
%               robustness number: Smax <= 2 is a common design target, and
%               it bounds BOTH margins from below.
%
%   Computed by direct frequency sweep rather than by calling `margin`, so it
%   behaves identically in MATLAB and Octave and shows what the numbers mean.

    if nargin < 4 || isempty(w)
        w = logspace(-2, 3, 4000);
    end
    n = size(A,1);
    L = zeros(size(w));
    for i = 1:numel(w)
        L(i) = K*((1i*w(i)*eye(n) - A)\B);
    end

    magL = abs(L);
    phL  = unwrap(angle(L))*180/pi;

    % --- gain crossover: |L| = 1 ---
    m.wc = NaN; m.PM_deg = NaN;
    idx = find(magL(1:end-1) >= 1 & magL(2:end) < 1, 1, 'last');
    if isempty(idx)
        idx = find(magL(1:end-1) < 1 & magL(2:end) >= 1, 1, 'first');
    end
    if ~isempty(idx)
        f = (1 - magL(idx))/(magL(idx+1) - magL(idx));
        m.wc = w(idx) + f*(w(idx+1) - w(idx));
        phc  = phL(idx) + f*(phL(idx+1) - phL(idx));
        m.PM_deg = 180 + phc;
        % fold into (-180, 180]
        m.PM_deg = mod(m.PM_deg + 180, 360) - 180;
    end

    % --- phase crossover: angle(L) = -180 deg ---
    m.wpi = NaN; m.GM_dB = Inf;
    ph180 = phL + 180;
    sgn = sign(ph180);
    ic = find(sgn(1:end-1).*sgn(2:end) < 0);
    best = Inf;
    for j = 1:numel(ic)
        k = ic(j);
        f = -ph180(k)/(ph180(k+1) - ph180(k));
        wj = w(k) + f*(w(k+1) - w(k));
        mj = magL(k) + f*(magL(k+1) - magL(k));
        if mj < 1 && (1/mj) < best
            best = 1/mj; m.wpi = wj;
        end
    end
    if isfinite(best)
        m.GM_dB = 20*log10(best);
    end

    % --- peak sensitivity ---
    m.Smax = max(1./abs(1 + L));
    m.w    = w;
    m.L    = L;
end
