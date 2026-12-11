function [F, mode] = simscape_controller(x, v, th_s, w_s, S)
%#codegen
% SIMSCAPE_CONTROLLER  Body of the MATLAB Function block that drives a
% Simscape Multibody cart-pendulum: energy swing-up, then LQR balance.
%
%   INPUTS  (all Simulink signals, SI units)
%     x    prismatic joint position          m
%     v    prismatic joint velocity          m/s
%     th_s revolute joint angle              rad   -- AS YOUR MODEL DEFINES IT
%     w_s  revolute joint velocity           rad/s
%     S    parameter struct from simscape_setup (Scope: Parameter)
%
%   OUTPUT
%     F    force to the prismatic joint      N     (already saturated)
%     mode 0 while pumping, 1 while balancing
%
%   ANGLE CONVENTION. The project measures theta from the UPWARD vertical
%   (0 = upright, pi = hanging). A Simscape revolute joint built with the rod
%   hanging reads 0 down there instead, and its sign depends on which way the
%   joint's rotation axis points -- which cannot be guessed from the outside.
%   Both are absorbed by two numbers:
%
%       theta = S.th_sign * th_s + S.th_offset
%
%   Run simscape_verify_plant.m once on an open-loop log; it reports the value
%   of S.th_sign your model needs. Getting this wrong is the single most
%   likely reason a correct controller drives a correct plant into the floor.
%
%   MODE LATCH. The gate is a window, not a permanent decision: without a
%   latch the controller would flick back to pumping every time the balanced
%   pendulum wanders a degree. It latches into balancing on first entry and
%   releases only if the pendulum genuinely falls (past S.release_th), so a
%   knocked-over pendulum swings itself back up instead of sitting there.

    persistent latched
    if isempty(latched)
        latched = false;
    end

    % ---- into the project's convention ---------------------------------
    th  = S.th_sign*th_s + S.th_offset;
    thd = S.th_sign*w_s;
    thw = mod(th + pi, 2*pi) - pi;          % wrapped to (-pi, pi]

    % ---- which controller has it ---------------------------------------
    if abs(thw) < S.gate_th && abs(thd) < S.gate_w
        latched = true;
    end
    if abs(thw) > S.release_th
        latched = false;                     % it fell; go back to pumping
    end

    if latched || ~S.enable_swingup
        % ---- LQR balance, about the reference cart position ------------
        mode = 1;
        F = -( S.K(1)*(x - S.x_ref) + S.K(2)*thw + S.K(3)*v + S.K(4)*thd );
    else
        % ---- speed-bounded energy pump ---------------------------------
        %
        % Energy enters through cart ACCELERATION, dE/dt = -l m cos(th) thd
        % xddot, so commanding cart VELOCITY to a square wave that flips with
        % the pendulum phase bounds the speed at S.V by construction while
        % still delivering a large acceleration at every flip.
        %
        % The taper multiplies that reference by how far the pendulum still is
        % from the target energy, so the pump eases off as it arrives and
        % REVERSES if it overshoots. Without it the pump keeps adding energy
        % and a low-friction plant sails straight through the catch window.
        mode = 0;

        E    = 0.5*(S.I + S.m*S.l^2)*thd^2 + S.m*S.g*S.l*cos(th);
        Etgt = S.m*S.g*S.l + S.Eov;          % + what friction will cost on the way up

        if S.dE > 0
            s = max(-1, min(1, (Etgt - E)/S.dE));
        else
            s = 1;                            % no taper: the classical pump
        end

        sw = sign(thd*cos(th));
        if sw == 0
            sw = 1;                           % exactly hanging and still: nudge
        end

        v_ref = -S.V*s*sw;
        F = S.kp*(v_ref - v) - S.kx*(x - S.x_ref);

        if abs(v) > S.V                       % brake a tracking overshoot
            F = F - S.kbrk*(abs(v) - S.V)*sign(v);
        end
    end

    % ---- the actuator limit is real ------------------------------------
    F = max(min(F, S.u_max), -S.u_max);
end
