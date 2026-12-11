function [Lk, ok] = kalman_gain(A, G, C, W, V)
% KALMAN_GAIN  Steady-state Kalman filter gain, computed robustly.
%
%   Solves the filter algebraic Riccati equation
%       A P + P A' - P C' V^{-1} C P + G W G' = 0 ,      Lk = P C' V^{-1}
%
%   Why this wrapper exists: the obvious call is lqe(A,G,C,W,V), and that is
%   what it tries first. But when the assumed process noise is inflated far
%   above the sensor noise -- exactly what loop transfer recovery does in
%   trial 6 -- the underlying Schur reordering becomes ill-conditioned and the
%   solver can fail outright on some builds (observed in Octave at particular
%   values of the noise ratio, while neighbouring values solve fine). Rather
%   than let a numerical quirk put holes in a sweep, fall back to the dual
%   continuous-time Riccati solver, and if that also fails, nudge the noise
%   scaling by a fraction of a percent and retry: the gain is a continuous
%   function of W, so a 0.1% perturbation is physically meaningless and
%   numerically sufficient.
%
%   ok = false means every route failed, and the caller should skip the point
%   rather than plot a wrong number.

    Lk = []; ok = false;

    try
        Lk = lqe(A, G, C, W, V);
        if all(isfinite(Lk(:))) && max(real(eig(A - Lk*C))) < 0
            ok = true; return;
        end
    catch
        % fall through
    end

    for nudge = [1, 1.001, 0.999, 1.01, 0.99]
        try
            P  = care(A', C', G*(W*nudge)*G', V);
            Lt = P*C'/V;
            if all(isfinite(Lt(:))) && max(real(eig(A - Lt*C))) < 0
                Lk = Lt; ok = true; return;
            end
        catch
            % try the next nudge
        end
    end
end
