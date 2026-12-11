function [F, mode, latched] = pend_ctrl(z, latched, S)
%#codegen
% PEND_CTRL  The controller: energy swing-up, then LQR balance.
%
%   [F, mode, latched] = pend_ctrl(z, latched, S)
%
%   z        [x; th; xd; thd], th = 0 upright (pend_params convention)
%   latched  true once the balance controller has caught the pendulum
%   S        gains, from pend_design
%   F        force on the cart, N, already saturated at S.u_max
%   mode     0 swing-up, 1 balance
%
%   This is the ONLY copy of the control law. pend_sim calls it to simulate
%   and tune; the MATLAB Function block in Pendulum.slx calls it too, keeping
%   the latch in a persistent. What is tuned is what runs.
%
%   HAND-OFF. Balance takes over when the pendulum enters the window
%   |th| < gate_th with |thd| < gate_w, and keeps it until the pendulum really
%   falls (|th| > release_th). Without the latch the law would flick back to
%   pumping each time the balanced rod wandered a degree; with the release, a
%   knocked-over pendulum swings itself back up.
%
%   SWING-UP. Energy enters through cart acceleration,
%       dE/dt = -B cos(th) thd xdd - b1 thd^2,    E = C thd^2/2 + g B cos(th),
%   so a quick change dv of cart velocity adds dE = -B cos(th) thd dv: most
%   where |thd| is largest, i.e. as the rod passes the bottom. The cart
%   velocity is therefore driven to a square wave
%       v_ref = -V s sign(sin th)
%   that flips each time the rod passes under the pivot -- the velocity form
%   of the bang-bang law xdd = -a sign(thd cos th), whose integral it is.
%   Speed stays bounded by V, and every flip is a hard acceleration at the
%   moment it transfers the most energy. s tapers the square
%   wave by the remaining energy error, so the pump eases off near the top
%   and reverses if it overshoots. It pumps only while the rod is below the
%   pivot: above it cos(th) > 0, the same change of velocity would move the
%   energy the other way, and the taper would regulate it away from the
%   target. There the cart coasts and the rod rises on what it already has.
%   -kx x keeps the cart near the rail centre;
%   kbrk brakes any overshoot of V at the flips. Near either end of the rail
%   the outward speed is capped at sqrt(2 a_brake room), so the cart can
%   always stop in the travel it has left: the last, slow swings before the
%   top are what would otherwise carry it off the end.

    x = z(1); th = z(2); v = z(3); thd = z(4);
    thw = mod(th + pi, 2*pi) - pi;               % wrapped to [-pi, pi)

    if abs(thw) < S.gate_th && abs(thd) < S.gate_w
        latched = true;
    end
    if abs(thw) > S.release_th
        latched = false;
    end

    if latched || S.swingup == 0
        mode = 1;
        F = -(S.K(1)*(x - S.x_ref) + S.K(2)*thw + S.K(3)*v + S.K(4)*thd);
    else
        mode = 0;
        E   = 0.5*S.C*thd^2 + S.g*S.B*cos(th);
        s   = min(1, max(-1, (S.g*S.B + S.Eov - E)/S.dE));
        dir = sign(sin(th));
        if dir == 0
            dir = 1;                              % exactly hanging: nudge it
        end
        if cos(th) <= 0
            v_ref = -S.V*s*dir;                   % rod below the pivot: pump
        else
            v_ref = v;                            % above it: coast
        end

        % rail guard: never ask for an outward speed the cart could not shed
        % (at S.a_brake) before reaching the end of its travel
        room  = S.x_max - S.x_margin - sign(v_ref)*x;
        v_cap = sqrt(2*S.a_brake*max(room, 0));
        v_ref = sign(v_ref)*min(abs(v_ref), v_cap);

        F = S.kp*(v_ref - v) - S.kx*(x - S.x_ref);
        if abs(v) > S.V
            F = F - S.kbrk*(abs(v) - S.V)*sign(v);
        end
    end

    F = min(S.u_max, max(-S.u_max, F));
end
