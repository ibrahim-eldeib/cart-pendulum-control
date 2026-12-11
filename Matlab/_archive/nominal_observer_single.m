function [L, obs_poles] = nominal_observer_single(p, K)
% NOMINAL_OBSERVER_SINGLE  The Luenberger observer used in trials 5 and 6.
%
%   Placed at roughly three to four times the controller's speed, so the
%   estimate settles well before the controller needs it. Recomputed on demand
%   rather than loaded from a file, so no trial depends on another having run.

    [A, ~, C] = linear_model_single(p, 'both');
    if nargin < 2 || isempty(K), K = nominal_design_single(p); end
    [~, B] = linear_model_single(p, 'both');

    ctrl_speed = max(abs(real(eig(A - B*K))));
    obs_poles  = [-3, -3.5, -4, -4.5] * ctrl_speed;
    L = place(A', C', obs_poles)';
end
