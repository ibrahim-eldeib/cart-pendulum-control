function [A, B, C, D, info] = linear_model_single(p, output_set)
% LINEAR_MODEL_SINGLE  State-space model of the cart + single pendulum,
%   linearized about the UPRIGHT equilibrium.
%
%   [A,B,C,D,info] = linear_model_single(p)
%   [A,B,C,D,info] = linear_model_single(p, 'both'|'theta'|'x'|'full')
%
%   State   x = [ x ; theta ; xdot ; thetadot ],  upright is x = 0
%   Input   u = horizontal force on the cart (N)
%   Output  chosen by output_set:
%             'both'  (default) y = [x ; theta]   -- what a real rig measures
%                                                    with two encoders
%             'x'     y = x                       -- cart position only
%             'theta' y = theta                   -- pendulum angle only
%             'full'  y = x (all four states)     -- for design studies that
%                                                    assume full state feedback
%
%   The linearization is done by CENTRAL FINITE DIFFERENCES on the nonlinear
%   dynamics rather than by differentiating the algebra by hand. Two reasons:
%   it needs no Symbolic Math Toolbox, and it cannot drift out of step with
%   dynamics_single.m the way a separately maintained analytic Jacobian can.
%   trial1 checks the result against the nonlinear response directly.
%
%   info carries the equilibrium and a plain-language note on structure.

    if nargin < 2 || isempty(output_set), output_set = 'both'; end

    z_eq = zeros(4,1);       % upright, at the rail centre, at rest
    u_eq = 0;
    [A, B] = linearize_fd(@(z,u) dynamics_single(z,u,p), z_eq, u_eq);

    switch lower(output_set)
        case 'both'
            C = [1 0 0 0;
                 0 1 0 0];
            D = [0; 0];
        case 'x'
            C = [1 0 0 0];      D = 0;
        case 'theta'
            C = [0 1 0 0];      D = 0;
        case 'full'
            C = eye(4);         D = zeros(4,1);
        otherwise
            error('linear_model_single: unknown output set "%s"', output_set);
    end

    info.z_eq        = z_eq;
    info.u_eq        = u_eq;
    info.output_set  = output_set;
    info.state_names = {'x (m)', 'theta (rad)', 'xdot (m/s)', 'thetadot (rad/s)'};
    info.poles       = eig(A);
end
