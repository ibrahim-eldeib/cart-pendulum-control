function p = params_from_smimport(smiData, b0, b1, g, limits, mount)
% PARAMS_FROM_SMIMPORT  Read the plant parameters straight out of a Simscape
% Multibody import data file (the *_DataFile.m that smimport generates).
%
%   p = params_from_smimport(smiData)
%   p = params_from_smimport(smiData, b0, b1, g, limits)
%
%     smiData  the struct created by running your Pendulum_DataFile.m
%     b0, b1   rail and pivot viscous damping, default 0 (ideal joints)
%     g        gravity, default 9.80665 (Simscape's default)
%     limits   optional [u_max, x_max, v_max] -- force, travel and speed
%              limits for YOUR rig. These are properties of the hardware, not
%              of the CAD, so they do not come from the file. Defaults are
%              the project's, which for a small rig are usually wrong; see
%              what this function prints about them.
%     mount    where the revolute joint sits on the pendulum. Omit it and the
%              file's own F[...] frame is used. If you built the model by hand
%              and are NOT using smimport's rigid transforms, say so here:
%                'x' | 'y' | 'z'   rotation axis in the pendulum solid's own
%                                  frame, with the pivot at the solid's origin
%                struct('axis',[ax ay az], 'pivot_mm',[px py pz])  for anything
%                                  else, in the solid's frame, mm
%
%   THE MASS PROPERTIES TRANSFER; THE FRAMES DO NOT. Mass, centre of mass and
%   the inertia tensor are facts about a part, true whatever frames you hang
%   it in. The pivot position and the rotation axis are not -- they depend on
%   how YOU attach the joint, and l and I_axis both follow from them. So the
%   solid data is worth taking from the file even if you ignore everything
%   else in it, and the 'mount' argument is how you say where the joint went.
%
%   WHAT IT DOES. The file gives every solid's mass, centre of mass and
%   inertia tensor in its own reference frame, and every joint frame as a
%   translation plus an axis-angle rotation. That is everything needed for
%   the three groups the dynamics depend on:
%
%     A = m_cart + m_pend            the rail is grounded, so it drops out
%     B = m_pend * l                 l = perpendicular distance from the
%                                        revolute AXIS to the pendulum's COM
%     C = I_axis + m_pend * l^2      I_axis = the pendulum's inertia about a
%                                        line through its COM parallel to
%                                        the rotation axis
%
%   Getting l and I_axis right means working in the joint's frame rather than
%   the solid's: the axis is the follower frame's z expressed in the solid's
%   coordinates, l is the component of the COM offset PERPENDICULAR to it,
%   and I_axis is a'*I*a with the full tensor, products of inertia included.
%   Reading a single number off the MoI line and hoping it is the right one
%   works only when the CAD happens to be axis-aligned.
%
%   WHICH BODY IS WHICH is taken from the joint IDs, not from the names: the
%   prismatic joint's follower is the cart, the revolute joint's follower is
%   the pendulum. So a renamed part still resolves correctly.
%
%   VERIFY IT. These numbers describe the frames in the DATA FILE. If you
%   built your model by hand rather than by running smimport, your joint
%   frames may sit somewhere else, and then l is different -- silently. One
%   free-swing run settles it: this function prints the period these
%   parameters predict, and verify_swing_period (in _archive/) compares it
%   with your model's. simscape_verify_plant makes the same check from a
%   driven run, and is the one you need anyway for th_sign.

    if nargin < 2 || isempty(b0), b0 = 0; end
    if nargin < 3 || isempty(b1), b1 = 0; end
    if nargin < 4 || isempty(g),  g  = 9.80665; end

    MM  = 1e-3;      % the file is in mm
    KMM = 1e-6;      % ... and kg*mm^2

    % ---- which body hangs off which joint --------------------------------
    if ~isfield(smiData, 'RevoluteJoint') || ~isfield(smiData, 'PrismaticJoint')
        error('params_from_smimport: need both a prismatic and a revolute joint in smiData');
    end
    rev_id = char(smiData.RevoluteJoint(1).ID);      % "[Cart-1:-:Pen-1]"
    pri_id = char(smiData.PrismaticJoint(1).ID);     % "[Rod-1:-:Cart-1]"
    [~, pend_body] = split_joint_id(rev_id);
    [~, cart_body] = split_joint_id(pri_id);

    m_cart = solid_mass(smiData, cart_body);
    [m_pend, com, Itens] = solid_props(smiData, pend_body, MM, KMM);

    % ---- the revolute joint's frame on the pendulum -----------------------
    if nargin < 6 || isempty(mount)
        [t_F, R_F] = find_transform(smiData, ['F' rev_id], MM);
        a = R_F(:,3);                   % a revolute turns about its frame's z
        mnt = 'the data file''s own joint frame';
    elseif ischar(mount) || (~isstruct(mount) && ~isnumeric(mount))
        ax = lower(char(mount));
        a = double([ax=='x'; ax=='y'; ax=='z']);
        if ~any(a)
            error('params_from_smimport: mount must be ''x'', ''y'', ''z'' or a struct');
        end
        t_F = [0;0;0];
        mnt = sprintf('pivot at the solid''s origin, axis along its %s', upper(ax));
    else
        a   = mount.axis(:);
        if isfield(mount, 'pivot_mm'), t_F = mount.pivot_mm(:)*MM; else, t_F = [0;0;0]; end
        mnt = 'the mount you specified';
    end
    a = a/norm(a);

    d  = com - t_F;                     % pivot -> centre of mass
    d_perp = d - (d'*a)*a;
    l  = norm(d_perp);
    if l < 1e-6
        error(['params_from_smimport: the pendulum''s centre of mass lies ON the ' ...
               'rotation axis, %.1f mm along it, so gravity exerts no torque about ' ...
               'that axis -- the part would spin about its own length instead of ' ...
               'swinging. The revolute''s z must be PERPENDICULAR to the rod. ' ...
               'Pass mount = ''x'' or ''y'', or add a rigid transform at the joint.'], ...
               1000*norm(d));
    end
    I_axis = a' * Itens * a;            % inertia about the axis, through the COM

    A = m_cart + m_pend;
    B = m_pend*l;
    C = I_axis + m_pend*l^2;

    p = params_from_model(A, B, C, b0, b1, g);
    if nargin >= 5 && ~isempty(limits)
        p.u_max = limits(1); p.x_max = limits(2); p.v_max = limits(3);
    end

    % ---- report ------------------------------------------------------------
    T_pred = 2*pi*sqrt(C/(g*B));
    lam    = max(real(eig(linear_model_single(p, 'both'))));

    fprintf('\n=== Plant from the smimport data file ===\n\n');
    fprintf('  cart      %-14s %10.6f kg\n', cart_body, m_cart);
    fprintf('  pendulum  %-14s %10.6f kg\n', pend_body, m_pend);
    fprintf('  joint frame taken from: %s\n', mnt);
    fprintf('  rotation axis in the pendulum''s frame  [%+.3f %+.3f %+.3f]\n', a);
    fprintf('  pivot to COM, perpendicular to it       %.5f m\n', l);
    fprintf('  inertia about that axis, at the COM     %.3e kg m^2\n\n', I_axis);
    fprintf('  A = M + m     %12.6f kg\n', A);
    fprintf('  B = m*l       %12.6f kg m\n', B);
    fprintf('  C = I + m l^2 %12.3e kg m^2\n\n', C);
    fprintf('  open-loop unstable pole %+.3f rad/s (tilt doubles every %.0f ms)\n', ...
        lam, 1000*log(2)/lam);
    fprintf('  PREDICTED free-swing period %.4f s  <- check this against one run\n\n', T_pred);

    % ---- sanity on the limits ----------------------------------------------
    a_max = p.u_max/A;
    fprintf('  Limits currently set: u_max %.2f N, x_max %.2f m, v_max %.2f m/s\n', ...
        p.u_max, p.x_max, p.v_max);
    fprintf('  %.2f N on %.4f kg is %.0f m/s^2, or %.0f g.\n', p.u_max, A, a_max, a_max/9.81);
    if a_max > 50
        fprintf('  That is not a plausible actuator for a rig this light. Pass a\n');
        fprintf('  realistic [u_max x_max v_max] as the fifth argument -- the force\n');
        fprintf('  limit is what sets the whole design, and an unreachable one makes\n');
        fprintf('  every result optimistic.\n');
    end
    fprintf('\n');
end

% =====================================================================
function [base, follower] = split_joint_id(id)
% "[Cart-1:-:Pen-1]" -> "Cart-1", "Pen-1"
    id = strrep(strrep(id, '[', ''), ']', '');
    k = strfind(id, ':-:');
    if isempty(k), error('params_from_smimport: cannot parse joint ID "%s"', id); end
    base = strtrim(id(1:k(1)-1));
    follower = strtrim(id(k(1)+3:end));
end

function m = solid_mass(smiData, body)
    [m, ~, ~] = solid_props(smiData, body, 1e-3, 1e-6);
end

function [m, com, I] = solid_props(smiData, body, MM, KMM)
% Solid IDs look like "Pen*:*Default"; bodies like "Pen-1".
    stem = regexprep(body, '-\d+$', '');
    hit = [];
    for i = 1:numel(smiData.Solid)
        sid = char(smiData.Solid(i).ID);
        if strncmp(sid, [stem '*'], numel(stem)+1)
            hit = i; break;
        end
    end
    if isempty(hit)
        error('params_from_smimport: no Solid in the file matches body "%s"', body);
    end
    m   = smiData.Solid(hit).mass;
    com = smiData.Solid(hit).CoM(:)*MM;
    MoI = smiData.Solid(hit).MoI(:)*KMM;      % [Ixx Iyy Izz]
    PoI = smiData.Solid(hit).PoI(:)*KMM;      % [Iyz Izx Ixy], Simscape's order
    I = [ MoI(1), -PoI(3), -PoI(2);
         -PoI(3),  MoI(2), -PoI(1);
         -PoI(2), -PoI(1),  MoI(3)];
end

function [t, R] = find_transform(smiData, id, MM)
    hit = [];
    for i = 1:numel(smiData.RigidTransform)
        if strcmp(char(smiData.RigidTransform(i).ID), id), hit = i; break; end
    end
    if isempty(hit)
        error('params_from_smimport: no RigidTransform with ID "%s"', id);
    end
    t  = smiData.RigidTransform(hit).translation(:)*MM;
    ax = smiData.RigidTransform(hit).axis(:);
    th = smiData.RigidTransform(hit).angle;
    if norm(ax) < eps
        R = eye(3);
    else
        ax = ax/norm(ax);
        K  = [    0,   -ax(3),  ax(2);
               ax(3),      0,  -ax(1);
              -ax(2),  ax(1),      0];
        R = eye(3) + sin(th)*K + (1-cos(th))*(K*K);      % Rodrigues
    end
end
