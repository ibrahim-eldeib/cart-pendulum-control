function [F, xp] = dpend_ctrl(y, xp, S)
%#codegen
% DPEND_CTRL  Balance controller for the double pendulum: LQR, with or
% without a Kalman filter.
%
%   [F, xp] = dpend_ctrl(y, xp, S)
%
%   y    S.observer = 0:  the full state z = [x th1 th2 xd th1d th2d]
%        S.observer = 1:  only the encoders,  y = [x th1 th2] (a full z
%                         may be passed too: only its first three are read,
%                         so the Simulink block can pass one fixed size)
%   xp   the filter's prediction of z for THIS sample (from the last call);
%        ignored without the filter. Start it at [y; 0 0 0].
%   F    force on the cart, N, saturated at S.u_max
%
%   With the filter, every sample does the three steps of a discrete
%   current estimator:
%       correct   zh = xp + M (y - C xp)      M  steady-state Kalman gain
%       control   F  = sat(-K (zh - z_ref))
%       predict   xp = Ad zh + Bd F           for the next sample
%   so the force uses this sample's measurement (no extra delay). Like
%   pend_ctrl, this is the ONLY copy of the law: dpend_sim calls it, and so
%   does the MATLAB Function block in DoublePendulum.slx.

    zref = [S.x_ref; 0; 0; 0; 0; 0];
    if S.observer
        y = y(:);
        zh = xp + S.M*(y(1:3) - S.Cy*xp);
    else
        zh = y(:);
    end
    zh(2) = mod(zh(2) + pi, 2*pi) - pi;         % angles wrapped to [-pi, pi)
    zh(3) = mod(zh(3) + pi, 2*pi) - pi;

    F = -S.K*(zh - zref);
    F = min(S.u_max, max(-S.u_max, F));

    if S.observer
        xp = S.Ad*zh + S.Bd*F;
    else
        xp = zh;
    end
end
