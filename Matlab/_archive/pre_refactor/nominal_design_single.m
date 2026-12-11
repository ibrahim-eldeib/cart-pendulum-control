function [K, Qb, Rb, sweep] = nominal_design_single(p, rfac)
% NOMINAL_DESIGN_SINGLE  The LQR balance design used throughout this project.
%
%   [K, Qb, Rb]        = nominal_design_single(p)
%   [K, Qb, Rb, sweep] = nominal_design_single(p)   also returns the R sweep
%
%   This function exists so that every trial can obtain the same nominal gain
%   without depending on another trial having been run first. It used to be
%   saved to a .mat file by trial 4 and loaded by trials 5-9, which meant those
%   trials failed outright if run on their own -- exactly the sort of hidden
%   ordering dependency that makes a set of scripts fragile. Recomputing costs
%   milliseconds and removes the dependency entirely.
%
%   WEIGHTS. Chosen by Bryson's rule: weight each state by
%   1/(largest acceptable value)^2 and the input by 1/(largest input)^2, so the
%   numbers mean something physical rather than being picked by taste.
%
%   R SCALING. The Bryson point itself demands about 10 N, above the 6 N
%   actuator limit, so R is scaled up until the design fits. The sweep below
%   finds the fastest scaling that stays inside the limit, simulating the
%   linear closed loop from a 5 deg tilt to measure peak force. Trial 4 prints
%   the whole sweep; the other trials just take the winner.

    [A, B] = linear_model_single(p, 'both');

    % Largest values we are willing to see, and the actual actuator limit.
    x_ok  = 0.30;            % m
    th_ok = deg2rad(6);      % rad
    xd_ok = 0.80;            % m/s
    td_ok = 1.50;            % rad/s

    Qb = diag([1/x_ok^2, 1/th_ok^2, 1/xd_ok^2, 1/td_ok^2]);
    Rb = 1/p.u_max^2;

    % The sweep grid. The default is the one trial 4 reports; a caller with a
    % different plant (simscape_setup, say) can pass a wider one, since a
    % heavier cart or a weaker actuator may need R far above the Bryson value
    % before the design fits.
    if nargin < 2 || isempty(rfac)
        rfac = [100 10 1 0.1 0.01];
    end
    theta0 = deg2rad(5);
    z0 = [0; theta0; 0; 0];
    dt = 1e-4; T = 8; nst = round(T/dt); t = (0:nst)'*dt;

    sweep = struct();
    for i = 1:numel(rfac)
        Ki  = lqr(A, B, Qb, Rb*rfac(i));
        Acl = A - B*Ki;
        z = z0; Z = zeros(nst+1,4); Z(1,:) = z'; U = zeros(nst+1,1); U(1) = -Ki*z;
        for k = 1:nst
            z = z + dt*(Acl*z);
            Z(k+1,:) = z'; U(k+1) = -Ki*z;
        end
        its = find(abs(Z(:,2)) > 0.02*abs(theta0), 1, 'last');
        sweep(i).rfac  = rfac(i);
        sweep(i).K     = Ki;
        sweep(i).Z     = Z;
        sweep(i).U     = U;
        sweep(i).t     = t;
        sweep(i).ts    = t(min(its+1, numel(t)));
        sweep(i).peaku = max(abs(U));
        sweep(i).slowest_pole = max(real(eig(Acl)));
    end

    % fastest design (smallest R factor) whose peak demand fits the actuator
    feasible = find([sweep.peaku] <= p.u_max, 1, 'last');
    fits = true;
    if isempty(feasible)
        % Nothing in the grid fits. That is information, not a bug: this plant
        % needs more actuator than it has for a 5 deg recovery. Return the
        % gentlest design and let the caller decide what to say about it.
        [~, feasible] = min([sweep.peaku]);
        fits = false;
        warning(['nominal_design_single: no design in the sweep fits u_max = %.2f N ' ...
                 '(gentlest needs %.2f N). Returning the gentlest.'], ...
                 p.u_max, sweep(feasible).peaku);
    end
    K = sweep(feasible).K;
    for i = 1:numel(sweep)
        sweep(i).chosen = (i == feasible);
        sweep(i).fits   = fits;
    end
end
