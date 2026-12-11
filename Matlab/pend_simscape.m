function out = pend_simscape(action, varargin)
% PEND_SIMSCAPE  Everything that touches Simscape/Pendulum.slx.
%
%   pend_simscape('plant', p)          set joints, converters and solver from p
%   p = pend_simscape('identify', p0)  measure A, B, C and the angle sign
%                                      from the model itself
%   pend_simscape('install', S, p)     add the controller at the model's top level
%   r = pend_simscape('run', S, p, 'swingup')
%   r = pend_simscape('run', S, p, 'balance', deg)
%                                      simulate the Simscape model closed loop;
%                                      r has pend_sim's format, so it can be
%                                      compared and animated the same way
%
%   The first call that changes the model saves a copy of the original as
%   Pendulum_backup.slx next to it. The plant subsystem 'Pendulum' is only
%   ever re-parameterised, never rewired.
%
%   WHY MEASURE THE PLANT FROM THE MODEL. The masses in the model come from
%   the STEP geometry at 1000 kg/m^3, and the pivot and axis from how the
%   joints were attached; the SolidWorks data file need not agree with either.
%   So 'identify' drives the model with a known force, logs all four joint
%   states, and fits the three inertial groups the dynamics depend on,
%       A xdd + B (cos th thdd - thd^2 sin th) = u - b0 xd
%       B (cos th xdd - g sin th) + C thdd     = -b1 thd,
%   by least squares, for both possible signs of the revolute angle; the
%   sign whose fit is exact is the model's. Then it re-simulates the same
%   input on pend_model with the fitted numbers and reports the mismatch.

    mdl = 'Pendulum';
    here = fileparts(mfilename('fullpath'));
    file = fullfile(here, '..', 'Simscape', [mdl '.slx']);

    cache = Simulink.fileGenControl('getConfig');     % keep slprj/ out of the project
    Simulink.fileGenControl('set', 'CacheFolder', fullfile(tempdir, 'pend_cache'), ...
        'CodeGenFolder', fullfile(tempdir, 'pend_cache'), 'createDir', true);
    restore = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cache));

    switch action
        case 'plant'
            backup(file);
            load_system(file);
            configure_plant(mdl, varargin{1});
            save_system(mdl);
            fprintf('Pendulum.slx: joints, converters and solver set.\n');
        case 'identify'
            out = identify(file, varargin{1});
        case 'install'
            backup(file);
            load_system(file);
            install(mdl, varargin{1}, varargin{2}, here);
            save_system(mdl);
            fprintf('Pendulum.slx: controller installed (S saved to Simscape/pend_S.mat).\n');
        case 'run'
            load_system(file);
            out = run_model(mdl, varargin{:});
        otherwise
            error('pend_simscape: unknown action "%s"', action);
    end
end

% =====================================================================
function backup(file)
    bak = strrep(file, '.slx', '_backup.slx');
    if ~exist(bak, 'file')
        copyfile(file, bak);
        fprintf('Original model saved as %s\n', bak);
    end
end

function h = joint(sub, kind)
% The Prismatic / Revolute Joint block inside the plant subsystem.
    b = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
    for i = 1:numel(b)
        ref = regexprep(get_param(b{i}, 'ReferenceBlock'), '\s+', ' ');
        if strcmp(ref, ['sm_lib/Joints/' kind ' Joint'])
            h = b{i}; return;
        end
    end
    error('pend_simscape: no %s Joint in %s', kind, sub);
end

function h = source_of(sub, outport)
% The block feeding one of the subsystem's outports (a PS-Simulink converter).
    pc = get_param([sub '/' outport], 'PortConnectivity');
    h = pc(1).SrcBlock;
end

% ---------------------------------------------------------------------
function configure_plant(mdl, p)
    sub = [mdl '/Pendulum'];
    pj = joint(sub, 'Prismatic');
    rj = joint(sub, 'Revolute');
    n = @(v) num2str(v, 8);

    % Prismatic (cart on rail): force in, viscous rail friction, hard end
    % stops at +-x_max (1e4 N/m, 10 N/(m/s): a firm rubber stop on 30 g).
    set_param(pj, 'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
        'SensePosition', 'on', 'SenseVelocity', 'on', ...
        'SpringStiffness', '0', 'SpringStiffnessUnits', 'N/m', ...
        'DampingCoefficient', n(p.b0), 'DampingCoefficientUnits', 'N/(m/s)', ...
        'LowerLimitSpecify', 'on', 'LowerLimitBound', n(-p.x_max), 'LowerLimitBoundUnits', 'm', ...
        'LowerLimitStiffness', '1e4', 'LowerLimitStiffnessUnits', 'N/m', ...
        'LowerLimitDamping', '10', 'LowerLimitDampingUnits', 'N/(m/s)', ...
        'LowerLimitTransitionRegionWidth', '1e-4', 'LowerLimitTransitionRegionWidthUnits', 'm', ...
        'UpperLimitSpecify', 'on', 'UpperLimitBound', n(p.x_max), 'UpperLimitBoundUnits', 'm', ...
        'UpperLimitStiffness', '1e4', 'UpperLimitStiffnessUnits', 'N/m', ...
        'UpperLimitDamping', '10', 'UpperLimitDampingUnits', 'N/(m/s)', ...
        'UpperLimitTransitionRegionWidth', '1e-4', 'UpperLimitTransitionRegionWidthUnits', 'm', ...
        'PositionTargetSpecify', 'on', 'PositionTargetValue', '0', ...
        'PositionTargetValueUnits', 'm', 'PositionTargetPriority', 'High', ...
        'VelocityTargetSpecify', 'on', 'VelocityTargetValue', '0', ...
        'VelocityTargetValueUnits', 'm/s', 'VelocityTargetPriority', 'High');

    % Revolute (pendulum): unactuated, pivot friction, NO limits (the
    % swing-up goes all the way round), start 5 deg off hanging.
    set_param(rj, 'TorqueActuationMode', 'NoTorque', 'MotionActuationMode', 'ComputedMotion', ...
        'SensePosition', 'on', 'SenseVelocity', 'on', ...
        'SpringStiffness', '0', 'SpringStiffnessUnits', 'N*m/rad', ...
        'DampingCoefficient', n(p.b1), 'DampingCoefficientUnits', 'N*m/(rad/s)', ...
        'LowerLimitSpecify', 'off', 'UpperLimitSpecify', 'off', ...
        'PositionTargetSpecify', 'on', 'PositionTargetValue', '5', ...
        'PositionTargetValueUnits', 'deg', 'PositionTargetPriority', 'High', ...
        'VelocityTargetSpecify', 'on', 'VelocityTargetValue', '0', ...
        'VelocityTargetValueUnits', 'deg/s', 'VelocityTargetPriority', 'High');

    % Converters: every unit explicit.
    fin = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
    for i = 1:numel(fin)
        if strcmp(regexprep(get_param(fin{i}, 'ReferenceBlock'), '\s+', ' '), ...
                  'nesl_utility/Simulink-PS Converter')
            set_param(fin{i}, 'Unit', 'N');
        end
    end
    set_param(source_of(sub, 'X'),  'Unit', 'm');
    set_param(source_of(sub, 'X'''), 'Unit', 'm/s');
    set_param(source_of(sub, 'T'),  'Unit', 'rad');
    set_param(source_of(sub, 'T'''), 'Unit', 'rad/s');

    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'MaxStep', '1e-3', 'RelTol', '1e-4', 'AbsTol', 'auto', 'StopTime', '15');
end

% ---------------------------------------------------------------------
function p = identify(file, p0)
    tmp = 'pend_ident_tmp';
    tfile = fullfile(tempdir, [tmp '.slx']);
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    copyfile(file, tfile, 'f');
    load_system(tfile);
    cleanup = onCleanup(@() close_ident(tmp, tfile));

    sub = [tmp '/Pendulum'];
    pj = joint(sub, 'Prismatic'); rj = joint(sub, 'Revolute');
    b0 = damping(pj, 'N/(m/s)');
    b1 = damping(rj, 'N*m/(rad/s)');
    mc = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
        'Regexp', 'on', 'ReferenceBlock', 'Mechanism');
    g = norm(str2num(get_param(mc{1}, 'GravityVector'))); %#ok<ST2NM>
    set_param(tmp, 'InitFcn', '');                % the copy lives outside the project

    % strip everything at the top level but the plant, then drive it
    lines = find_system(tmp, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    delete_line(lines);
    blks = find_system(tmp, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(blks)
        if ~strcmp(blks{i}, sub), delete_block(blks{i}); end
    end
    set_param(pj, 'LowerLimitSpecify', 'off', 'UpperLimitSpecify', 'off');
    set_param(rj, 'PositionTargetValue', '20', 'PositionTargetValueUnits', 'deg');

    % excitation: a chirp through the pendulum's resonance, 12 s
    T = 12; tu = (0:1e-4:T)';
    f = 0.3 + (2.5 - 0.3)*tu/T;
    u = 0.012*sin(2*pi*cumsum(f)*1e-4);
    assignin('base', 'pend_u_id', [tu u]);

    add_block('simulink/Sources/From Workspace', [tmp '/u'], 'VariableName', 'pend_u_id', ...
        'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
    add_block('simulink/Signal Routing/Mux', [tmp '/mux'], 'Inputs', '5');
    add_block('simulink/Sinks/To Workspace', [tmp '/log'], 'VariableName', 'y_id', ...
        'SaveFormat', 'Array', 'SampleTime', '1e-3');
    add_line(tmp, 'u/1', 'Pendulum/1');
    for k = 1:4, add_line(tmp, sprintf('Pendulum/%d', k), sprintf('mux/%d', k)); end
    add_line(tmp, 'u/1', 'mux/5');
    add_line(tmp, 'mux/1', 'log/1');
    set_param(tmp, 'StopTime', num2str(T), 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'MaxStep', '1e-3', 'RelTol', '1e-6', 'AbsTol', '1e-8', 'ReturnWorkspaceOutputs', 'on');
    so = sim(tmp);
    Y = so.y_id; dt = 1e-3;
    x = Y(:,1); v = Y(:,2); ths = Y(:,3); ws = Y(:,4); U = Y(:,5);

    % accelerations by central differences of the sensed velocities
    k = (3:size(Y,1)-2)';
    a  = (v(k+1) - v(k-1))/(2*dt);
    al = (ws(k+1) - ws(k-1))/(2*dt);

    best = inf;
    for sgn = [1 -1]
        th = sgn*ths(k) + pi; thd = sgn*ws(k); thdd = sgn*al;
        M1 = [a, cos(th).*thdd - thd.^2.*sin(th), zeros(size(a))];
        y1 = U(k) - b0*v(k);
        M2 = [zeros(size(a)), cos(th).*a - g*sin(th), thdd];
        y2 = -b1*thd;
        w  = norm(M1, 'fro')/norm(M2, 'fro');
        theta = [M1; w*M2] \ [y1; w*y2];
        e1 = norm(M1*theta - y1)/norm(y1);
        e2 = norm(M2*theta - y2)/norm(M2(:,3)*theta(3));
        if e1 + e2 < best
            best = e1 + e2; th_sign = sgn; ABC = theta; res = [e1 e2];
        end
    end

    p = pend_params(ABC(1), ABC(2), ABC(3), b0, b1);
    p.g = g;
    p.u_max = p0.u_max; p.x_max = p0.x_max; p.v_max = p0.v_max;
    p.th_sign = th_sign; p.th_offset = pi;

    % check: the same input through pend_model, from the same start
    z = [x(1); th_sign*ths(1) + pi; v(1); th_sign*ws(1)];
    n = size(Y,1); Zs = zeros(n, 4); Zs(1,:) = z'; h = 2.5e-4;
    uf = @(t) interp1(tu, u, t);
    for i = 1:n-1
        t0 = (i-1)*dt;
        for j = 1:4
            tt = t0 + (j-1)*h;
            k1 = pend_model(z, uf(tt), p);          k2 = pend_model(z + h/2*k1, uf(tt+h/2), p);
            k3 = pend_model(z + h/2*k2, uf(tt+h/2), p); k4 = pend_model(z + h*k3, uf(tt+h), p);
            z = z + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
        Zs(i+1,:) = z';
    end
    ex  = max(abs(Zs(:,1) - x));
    eth = max(abs(Zs(:,2) - (th_sign*ths + pi)));

    om_free = sqrt(g*p.B*p.A/(p.A*p.C - p.B^2));
    fprintf('\n=== Plant measured from Pendulum.slx ===\n');
    fprintf('  12 s chirp, 0.3-2.5 Hz, 0.012 N, from 20 deg; damping read from the joints\n');
    fprintf('  A = M + m      %.6f kg\n', p.A);
    fprintf('  B = m l        %.7f kg m\n', p.B);
    fprintf('  C = I + m l^2  %.5e kg m^2\n', p.C);
    fprintf('  b0 %.4g N/(m/s)   b1 %.4g N m/(rad/s)   g %.5f m/s^2\n', b0, b1, g);
    fprintf('  equivalent length C/B %.4f m   (drawn rod %.3f m)\n', p.C/p.B, p.L_draw);
    fprintf('  free-swing period: cart held %.4f s, cart free %.4f s\n', ...
        2*pi*sqrt(p.C/(g*p.B)), 2*pi/om_free);
    fprintf('  angle: th = %+d * th_s + pi   (revolute zero = hanging)\n', th_sign);
    fprintf('  fit residual %.1e / %.1e (relative)\n', res);
    fprintf('  re-simulated on pend_model: max error %.2f mm, %.3f deg over 12 s\n\n', ...
        1000*ex, rad2deg(eth));
    evalin('base', 'clear pend_u_id');
end

function b = damping(blk, want)
    b = str2double(get_param(blk, 'DampingCoefficient'));
    un = get_param(blk, 'DampingCoefficientUnits');
    if strcmp(un, 'N*m/(deg/s)'), b = b*180/pi; un = 'N*m/(rad/s)'; end
    if ~strcmp(un, want)
        error('pend_simscape: damping units %s, expected %s', un, want);
    end
end

function close_ident(tmp, tfile)
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    if exist(tfile, 'file'), delete(tfile); end
end

% ---------------------------------------------------------------------
function install(mdl, S, p, here)
% Top level:  plant outputs -> Mux -> ZOH(Ts) -> Controller -> plant input,
% plus a log of [x v th_s w_s F mode] and a scope.
    lines = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    delete_line(lines);
    blks = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(blks)
        if ~strcmp(blks{i}, [mdl '/Pendulum']), delete_block(blks{i}); end
    end
    set_param([mdl '/Pendulum'], 'Position', [420 80 560 240]);

    add_block('simulink/Signal Routing/Mux', [mdl '/Sensors'], 'Inputs', '4', ...
        'Position', [620 95 625 225], 'ShowName', 'off');
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sample'], 'SampleTime', 'S.Ts', ...
        'Position', [660 140 695 180]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Controller'], ...
        'Position', [300 120 380 200]);
    add_block('simulink/Signal Routing/Mux', [mdl '/LogMux'], 'Inputs', '3', ...
        'Position', [760 260 765 340], 'ShowName', 'off');
    add_block('simulink/Sinks/To Workspace', [mdl '/Log'], 'VariableName', 'sim_log', ...
        'SaveFormat', 'Array', 'SampleTime', 'S.Ts', 'Position', [810 285 880 315]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'NumInputPorts', '2', ...
        'Position', [810 360 850 420]);

    ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Controller']);
    ch.Script = sprintf([ ...
        'function [F, mode] = Controller(y, S)\n' ...
        '%% y = [x; v; th_s; w_s] from the plant, sampled every S.Ts.\n' ...
        '%% The control law is pend_ctrl.m -- the same code pend_sim runs.\n' ...
        'persistent latched\n' ...
        'if isempty(latched), latched = false; end\n' ...
        'z = [y(1); S.th_sign*y(3) + S.th_offset; y(2); S.th_sign*y(4)];\n' ...
        '[F, mode, latched] = pend_ctrl(z, latched, S);\n']);
    d = find(ch, '-isa', 'Stateflow.Data', 'Name', 'S');
    d.Scope = 'Parameter';

    for k = 1:4, add_line(mdl, sprintf('Pendulum/%d', k), sprintf('Sensors/%d', k)); end
    add_line(mdl, 'Sensors/1', 'Sample/1');
    add_line(mdl, 'Sample/1', 'Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Pendulum/1', 'autorouting', 'on');
    add_line(mdl, 'Sample/1', 'LogMux/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'LogMux/2', 'autorouting', 'on');
    add_line(mdl, 'Controller/2', 'LogMux/3', 'autorouting', 'on');
    add_line(mdl, 'LogMux/1', 'Log/1');
    add_line(mdl, 'Sample/1', 'Scope/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Scope/2', 'autorouting', 'on');

    % The model finds its own code: on load it puts Matlab/ (pend_ctrl) and
    % the project root (the plant's icon) on the path. S travels with it:
    % saved beside it, and loaded on initialisation unless the workspace
    % already has one -- so a tweak made in the workspace wins; clear S to
    % go back to the designed one.
    save(fullfile(here, '..', 'Simscape', 'pend_S.mat'), 'S', 'p');
    set_param(mdl, 'PostLoadFcn', sprintf([ ...
        'pend_dir = fileparts(get_param(bdroot, ''FileName''));\n' ...
        'addpath(fullfile(pend_dir, ''..'', ''Matlab''), fullfile(pend_dir, ''..''));\n' ...
        'clear pend_dir']));
    set_param(mdl, 'InitFcn', sprintf([ ...
        'pend_dir = fileparts(get_param(bdroot, ''FileName''));\n' ...
        'addpath(fullfile(pend_dir, ''..'', ''Matlab''));\n' ...
        'if ~exist(''S'', ''var'') || ~isstruct(S)\n' ...
        '    load(fullfile(pend_dir, ''pend_S.mat''), ''S'');\n' ...
        'end\n' ...
        'clear pend_dir']));
    set_param(mdl, 'ReturnWorkspaceOutputs', 'on', 'StopTime', '15');
end

% ---------------------------------------------------------------------
function r = run_model(mdl, S, p, scenario, tilt)
    rj = joint([mdl '/Pendulum'], 'Revolute');
    switch scenario
        case 'swingup'
            th_s0 = 5; T = 15;
        case 'balance'
            if nargin < 5, tilt = 10; end
            th_s0 = (tilt - 180)/p.th_sign;       % so that th = tilt
            S.swingup = 0; T = 8;
        otherwise
            error('pend_simscape: scenario must be ''swingup'' or ''balance''');
    end
    % Run with this S and this start angle, then put back both the joint
    % and whatever S the workspace had, so the saved model is left as it was.
    old   = get_param(rj, 'PositionTargetValue');
    dirty = get_param(mdl, 'Dirty');
    hadS  = evalin('base', 'exist(''S'', ''var'')');
    if hadS, S0 = evalin('base', 'S'); else, S0 = []; end
    set_param(rj, 'PositionTargetValue', num2str(th_s0, 10));
    assignin('base', 'S', S);
    cleanup = onCleanup(@() restore_run(mdl, rj, old, dirty, hadS, S0));

    so = sim(mdl, 'StopTime', num2str(T));
    L = so.sim_log;                               % [x v th_s w_s F mode]

    r.t = (0:size(L,1)-1)'*S.Ts;
    r.Z = [L(:,1), p.th_sign*L(:,3) + p.th_offset, L(:,2), p.th_sign*L(:,4)];
    r.U = L(:,5);
    r.M = L(:,6);
    r = pend_sim(S, p, r);
    r.source = 'Simscape';
end

function restore_run(mdl, rj, old, dirty, hadS, S0)
    set_param(rj, 'PositionTargetValue', old);
    set_param(mdl, 'Dirty', dirty);
    if hadS, assignin('base', 'S', S0); else, evalin('base', 'clear S'); end
end
