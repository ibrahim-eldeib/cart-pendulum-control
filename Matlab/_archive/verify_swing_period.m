function ok = verify_swing_period(E1, p)
% VERIFY_SWING_PERIOD  Check parameters taken from CAD against one simulation.
%
%   ok = verify_swing_period(E1, p)
%
%     E1.t   time vector from a free-swing run          s
%     E1.th  revolute angle, any sign or offset         rad
%     p      the parameter struct to check
%
%   THE RUN. Hold the cart -- prismatic Actuation > Motion = Provided by
%   Input, fed a Constant 0 -- set the revolute State Target to 5 deg with
%   High priority, simulate 6 s, and log the revolute angle.
%
%   WHY THIS ONE CHECK IS WORTH THE MINUTE. The free-swing frequency is
%   w^2 = g*B/C, so it tests the two parameters that CAD numbers most often
%   get wrong together: a length read in millimetres instead of metres, an
%   inertia quoted about the wrong axis, a pivot placed at the solid's origin
%   rather than where the joint really sits. Any of those moves the period by
%   a large factor. Mass errors do not show up here -- B and C scale together
%   -- which is why the identification also runs E2; but a period that matches
%   means the geometry and the frames agree, and that is the part CAD-to-
%   Simscape transcription gets wrong.

    [T_meas, sigma] = swing_period(E1.t, E1.th);
    B = p.m*p.l;
    C = p.I + p.m*p.l^2;
    T_pred = 2*pi*sqrt(C/(p.g*B));
    err = T_meas/T_pred - 1;

    fprintf('\n=== Free-swing check ===\n\n');
    fprintf('  predicted period %.4f s\n', T_pred);
    fprintf('  measured  period %.4f s   (%+.2f%%)\n', T_meas, 100*err);
    if sigma > 1e-4
        fprintf('  measured decay   %.4f 1/s  -> pivot damping b1 = %.5f N m/(rad/s)\n', ...
            sigma, 2*sigma*C);
    else
        fprintf('  no measurable decay: the pivot is ideal, b1 = 0\n');
    end

    ok = abs(err) < 0.02;
    fprintf('\n');
    if ok
        fprintf('  AGREES. The geometry and joint frames in your model match the\n');
        fprintf('  parameters. Go ahead with simscape_setup(p).\n\n');
    else
        fprintf('  DOES NOT AGREE. The ratio B/C in your model is off by %.0f%%,\n', ...
            100*((T_pred/T_meas)^2 - 1));
        fprintf('  so something about the geometry differs. Most likely, in order:\n');
        fprintf('    * the revolute joint sits at a different point on the pendulum\n');
        fprintf('      than the data file''s frame -- likely if you built the model\n');
        fprintf('      by hand rather than by running smimport\n');
        fprintf('    * the STEP file was read in mm where the block expects m\n');
        fprintf('    * the inertia was taken about the wrong axis\n');
        fprintf('  The measurement is the truth here, not the CAD. Either fix the\n');
        fprintf('  model, or identify the plant from experiments instead:\n');
        fprintf('    p = simscape_identify(E1, E2, E3);\n\n');
    end
end
