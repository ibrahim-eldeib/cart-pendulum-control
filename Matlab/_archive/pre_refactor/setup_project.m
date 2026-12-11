function setup_project()
% SETUP_PROJECT  One line of housekeeping, called at the top of every trial.
%
%   Under MATLAB this does nothing at all -- everything the project uses
%   (lqr, ctrb, ode45, fmincon) is in the Control System and Optimization
%   Toolboxes. It exists so the same scripts also run unmodified under GNU
%   Octave, where the equivalent packages have to be loaded explicitly.

    if exist('OCTAVE_VERSION', 'builtin') ~= 0
        pkg load control;
        pkg load optim;
    end
end
