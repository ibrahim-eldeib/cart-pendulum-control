function [u, mode] = swingup_pump(z, p, K_catch, V, kp, kx, kbrk, gate_deg, gate_w)
% SWINGUP_PUMP  Speed-bounded swing-up: velocity-reference energy pump.
%
%   [u, mode] = swingup_pump(z, p, K_catch, V, kp, kx, kbrk, gate_deg, gate_w)
%
%   The classical law (swingup_controller_single.m) holds the force sign for a
%   whole half-swing, so the cart keeps accelerating in one direction and ends
%   up far above 1 m/s. But energy enters through cart ACCELERATION,
%
%       dE/dt = -l m cos(th) thdot xddot ,
%
%   not through cart speed -- speed is only what accumulates when acceleration
%   is held one way for a long time. So instead of commanding force directly,
%   command the cart VELOCITY to a square wave that flips with the pendulum
%   phase and track it with a fast inner loop:
%
%       v_ref = -V sign(thdot cos th),    u = kp (v_ref - xdot) - kx x
%
%   Speed is bounded by construction at V, while each flip of the square wave
%   delivers a large acceleration exactly when it does the most good.
%
%   kbrk adds extra braking if the tracking transient overshoots V, so the
%   bound holds through the flips as well as between them.
%
%   Once the pendulum is inside the hand-off window (|th| < gate_deg and
%   |thdot| < gate_w) the linear gain K_catch takes over and mode returns 1.

    x = z(1); th = z(2); xd = z(3); thd = z(4);
    th_w = mod(th + pi, 2*pi) - pi;

    if abs(th_w) < deg2rad(gate_deg) && abs(thd) < gate_w
        mode = 1;
        u = -K_catch*[x; th_w; xd; thd];
    else
        mode = 0;
        v_ref = -V*sign(thd*cos(th));
        u = kp*(v_ref - xd) - kx*x;
        if abs(xd) > V
            u = u - kbrk*(abs(xd) - V)*sign(xd);
        end
    end

    u = max(min(u, p.u_max), -p.u_max);
end
