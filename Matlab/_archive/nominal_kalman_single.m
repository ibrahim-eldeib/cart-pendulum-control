function [Lk, W, V, G] = nominal_kalman_single(p)
% NOMINAL_KALMAN_SINGLE  The Kalman filter used in trials 6 and 8.
%
%   Noise model: a disturbance force on the cart (process noise entering
%   through B) plus encoder noise on the two measured outputs. Recomputed on
%   demand so no trial depends on another having run.

    [A, B, C] = linear_model_single(p, 'both');

    sigma_f  = 0.30;              % N,   1 sigma disturbance force
    sigma_x  = 2e-4;              % m,   position sensor
    sigma_th = deg2rad(0.05);     % rad, angle sensor

    G = B;
    W = sigma_f^2;
    V = diag([sigma_x^2, sigma_th^2]);

    [Lk, ok] = kalman_gain(A, G, C, W, V);
    if ~ok
        error('nominal_kalman_single: the filter Riccati solve failed');
    end
end
