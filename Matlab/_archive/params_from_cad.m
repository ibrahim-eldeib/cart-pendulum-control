function p = params_from_cad(m_cart, m_pend, l, I_axis, mode, b0, b1, g)
% PARAMS_FROM_CAD  Build the plant parameters straight from SolidWorks mass
% properties, instead of identifying them from experiments.
%
%   p = params_from_cad(m_cart, m_pend, l, I_com)
%   p = params_from_cad(m_cart, m_pend, l, I_pivot, 'pivot')
%   p = params_from_cad(m_cart, m_pend, l, I_axis, mode, b0, b1, g)
%
%     m_cart  mass of the body carried by the PRISMATIC joint        kg
%     m_pend  mass of the body carried by the REVOLUTE joint         kg
%     l       distance from the revolute AXIS to the pendulum's
%             centre of mass, measured perpendicular to that axis    m
%     I_axis  pendulum moment of inertia about the rotation axis     kg*m^2
%     mode    'com'   (default) I_axis is taken at the centre of mass
%             'pivot'           I_axis is taken at the joint axis
%     b0, b1  rail and pivot viscous damping, default 0 (ideal joints)
%     g       gravity, default 9.80665 to match Simscape's default
%
%   The stationary rail is not an argument: a body rigidly attached to the
%   world carries no dynamics, so its mass is irrelevant however heavy it is.
%   In the model as built, the solid between the World Frame and the prismatic
%   joint is exactly that.
%
%   WHERE THE NUMBERS COME FROM. In SolidWorks: Tools > Evaluate > Mass
%   Properties, with a coordinate system placed AT THE PIVOT and one axis
%   along the pendulum's rotation axis. Then read straight off:
%     m_pend  = Mass
%     l       = the centre-of-mass distance perpendicular to the rotation
%               axis, i.e. sqrt of the sum of squares of the two COM
%               coordinates that are NOT along that axis
%     I_pivot = the moment of inertia about the rotation axis in the block
%               "taken at the output coordinate system"  -> use mode 'pivot'
%     I_com   = the same component in "taken at the center of mass"
%               -> use mode 'com'
%   Either works; 'pivot' involves less arithmetic and no chance of applying
%   the parallel-axis theorem the wrong way round.
%
%   THE TRAP WORTH KNOWING ABOUT. SolidWorks reports the mass of the part with
%   its assigned MATERIAL. A Simscape File Solid set to "Calculate from
%   Geometry / Based on Density" uses whatever density is typed in the block,
%   1000 kg/m^3 by default, and that has nothing to do with the material. So
%   the numbers here describe the plant you designed while the model simulates
%   a different one, unless you reconcile them: set each File Solid's Inertia
%   > Based on = Mass and enter the SolidWorks mass, which makes Simscape
%   scale the density to match. Re-exporting through Simscape Multibody Link
%   does the same thing automatically and is the tidier route if you still
%   have the assembly open.
%
%   VERIFY IT ANYWAY. Numbers typed between two programs are a classic source
%   of silent factor-of-1000 errors. This function prints the free-swing
%   period the parameters predict; run one E1 experiment (cart held, pendulum
%   released from 5 deg) and check it with verify_swing_period. Thirty seconds
%   of work, and it catches millimetres-for-metres, grams-for-kilograms, and
%   an inertia quoted about the wrong axis.

    if nargin < 5 || isempty(mode),  mode = 'com';   end
    if nargin < 6 || isempty(b0),    b0 = 0;         end
    if nargin < 7 || isempty(b1),    b1 = 0;         end
    if nargin < 8 || isempty(g),     g  = 9.80665;   end

    if m_cart <= 0 || m_pend <= 0 || l <= 0 || I_axis <= 0
        error('params_from_cad: masses, length and inertia must all be positive');
    end

    A = m_cart + m_pend;
    B = m_pend*l;
    switch lower(mode)
        case 'com'
            C = I_axis + m_pend*l^2;            % parallel axis, COM -> pivot
        case 'pivot'
            C = I_axis;
            if C < 0.999*m_pend*l^2
                error(['params_from_cad: an inertia of %.5g kg m^2 about the pivot is ' ...
                       'less than m*l^2 = %.5g, which is impossible. Is that value ' ...
                       'actually taken at the centre of mass (mode ''com'')?'], ...
                       C, m_pend*l^2);
            end
        otherwise
            error('params_from_cad: mode must be ''com'' or ''pivot''');
    end

    p = params_from_model(A, B, C, b0, b1, g);

    T_pred = 2*pi*sqrt(C/(g*B));
    lam    = max(real(eig(linear_model_single(p, 'both'))));

    fprintf('\n=== Plant from CAD ===\n\n');
    fprintf('  A = M + m     %10.4f kg      (rail mass does not enter)\n', A);
    fprintf('  B = m*l       %10.4f kg m\n', B);
    fprintf('  C = I + m l^2 %10.4f kg m^2  about the pivot\n', C);
    fprintf('  b0 %.4f   b1 %.4f   g %.5f\n\n', b0, b1, g);
    fprintf('  equivalent pendulum: %.4f kg bob at %.4f m (cart %.4f kg)\n', p.m, p.l, p.M);
    fprintf('  open-loop unstable pole  %+.3f rad/s (tilt doubles every %.0f ms)\n', ...
        lam, 1000*log(2)/lam);
    fprintf('  PREDICTED free-swing period %.4f s\n\n', T_pred);
    fprintf('  Check that period before trusting any of this:\n');
    fprintf('    hold the cart, release the pendulum from 5 deg, log 6 s, then\n');
    fprintf('    verify_swing_period(E1, p)\n\n');

    q = params_single();
    d = max(abs([A/(q.M+q.m), B/(q.m*q.l), C/(q.I+q.m*q.l^2)] - 1));
    if d < 0.05
        fprintf('  Within %.1f%% of the project''s design plant -- the shipped gains apply.\n\n', 100*d);
    else
        fprintf('  Differs from the project''s design plant by up to %.0f%%.\n', 100*d);
        fprintf('  Pass this struct to simscape_setup(p) so the gains are redesigned.\n\n');
    end
end
