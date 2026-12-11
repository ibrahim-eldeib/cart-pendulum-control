function out = dpend_simscape(action, varargin)
% DPEND_SIMSCAPE  Everything that touches Simscape/DoublePendulum.slx.
%
%   dpend_simscape('build', p)          make DoublePendulum.slx from Pendulum.slx:
%                                       a second copy of the rod, hinged at
%                                       the tip of the first; joints,
%                                       converters and solver set from p
%   p = dpend_simscape('identify', p0)  measure the six inertial groups and
%                                       both angle signs from the model
%   dpend_simscape('install', S, p)     add the balance controller
%   r = dpend_simscape('run', S, p, tilt)     closed loop from [th1 th2] deg;
%                                       r has dpend_sim's format
%   dpend_simscape('video', S, p, tilt, file, done)  the same run, recorded
%                                       from the Mechanics Explorer to an MP4;
%                                       done() is called once the file is
%                                       complete (see sm_video: the video is
%                                       encoded only while MATLAB is idle)
%
%   The single pendulum's model is never touched: 'build' starts from a copy.
%   The plant subsystem is the single pendulum's, plus four blocks:
%       Hinge 2 offset (Rigid Transform), Revolute Joint2, Link 2 (File
%       Solid, the same Pen.STEP), and two PS-Simulink converters feeding
%       outports T2 and T2' (the RELATIVE angle and rate of the second hinge).
%   Same pattern as pend_simscape: build/install change the model, identify
%   measures it, run leaves it as it was.

    mdl  = 'DoublePendulum';
    here = fileparts(mfilename('fullpath'));
    sdir = fullfile(here, '..', 'Simscape');
    file = fullfile(sdir, [mdl '.slx']);

    cache = Simulink.fileGenControl('getConfig');
    Simulink.fileGenControl('set', 'CacheFolder', fullfile(tempdir, 'dpend_cache'), ...
        'CodeGenFolder', fullfile(tempdir, 'dpend_cache'), 'createDir', true);
    restore = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', cache));

    switch action
        case 'build'
            build(fullfile(sdir, 'Pendulum.slx'), file, mdl, varargin{1}, here);
            fprintf('DoublePendulum.slx built (second link at [%s] m in the first link''s frame).\n', ...
                num2str(get_tip(mdl), 4));
        case 'identify'
            out = identify(file, varargin{1});
        case 'install'
            load_system(file);
            install(mdl, varargin{1}, varargin{2}, sdir);
            save_system(mdl);
            fprintf('DoublePendulum.slx: controller installed (S saved to Simscape/dpend_S.mat).\n');
        case 'run'
            load_system(file);
            out = run_model(mdl, varargin{:});
        case 'video'
            load_system(file);
            if numel(varargin) < 5, varargin{5} = []; end
            out = run_model(mdl, varargin{1:3}, varargin{4}, varargin{5});
        otherwise
            error('dpend_simscape: unknown action "%s"', action);
    end
end

% =====================================================================
%  helpers to find blocks
% =====================================================================
function h = blocks_of(sub, ref)
    b = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
    h = {};
    for i = 1:numel(b)
        if strcmp(regexprep(get_param(b{i}, 'ReferenceBlock'), '\s+', ' '), ref)
            h{end+1} = b{i}; %#ok<AGROW>
        end
    end
end

function h = named(sub, name)
    h = [sub '/' name];
end

function ph = ports(b)
    ph = get_param(b, 'PortHandles');
end

function b = other_end(port)
% The block at the other end of a physical connection port.
    l = get_param(port, 'Line');
    b = '';
    if l < 0, return; end
    for f = {'SrcPortHandle', 'DstPortHandle'}
        hs = get_param(l, f{1});
        for k = 1:numel(hs)
            if hs(k) > 0 && hs(k) ~= port
                b = getfullname(get_param(hs(k), 'Parent'));
                return;
            end
        end
    end
end

function tip = get_tip(mdl)
    tip = str2num(get_param(named([mdl '/Pendulum'], 'Hinge 2 offset'), ...
        'TranslationCartesianOffset')); %#ok<ST2NM>
end

% =====================================================================
%  build
% =====================================================================
function build(src, file, mdl, p, here)
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    copyfile(src, file, 'f');
    load_system(file);
    sub = [mdl '/Pendulum'];

    rj1 = blocks_of(sub, 'sm_lib/Joints/Revolute Joint'); rj1 = rj1{1};
    pj  = ports(rj1);
    link1 = other_end(pj.RConn(1));                  % the File Solid on the follower

    % Where is the tip of link 1, in link 1's own frame? With the revolute at
    % zero the rod hangs (pend_simscape('identify') measured this), so its
    % axis points along gravity. Read the orientation of the follower frame
    % in the world at q1 = 0 and turn "down, L1 long" into that frame.
    tip = tip_in_link_frame(file, mdl, p.L1);

    % --- the four new blocks ------------------------------------------------
    pos = get_param(rj1, 'Position');  dx = 160;
    tr  = named(sub, 'Hinge 2 offset');
    add_block('sm_lib/Frames and Transforms/Rigid Transform', tr, ...
        'Position', pos + [dx 0 dx 0], 'RotationMethod', 'None', ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(tip(:)', 8), ...
        'TranslationCartesianOffsetUnits', 'm');
    rj2 = named(sub, 'Revolute Joint2');
    add_block(rj1, rj2, 'Position', pos + [2*dx 0 2*dx 0]);
    l2  = named(sub, 'Link 2');
    add_block(link1, l2, 'Position', get_param(link1, 'Position') + [2*dx 0 2*dx 0], ...
        'GraphicDiffuseColor', '[0.05 0.55 0.55]');
    set_param(l2, 'ExtGeomFileName', fullfile(here, '..', 'CAD', 'Pen.STEP'));

    conv = blocks_of(sub, 'nesl_utility/PS-Simulink Converter');
    cq = named(sub, 'PS-Simulink Converter T2');  cw = named(sub, 'PS-Simulink Converter T2d');
    add_block(conv{1}, cq, 'Position', pos + [2*dx 90 2*dx 90], 'Unit', 'rad');
    add_block(conv{1}, cw, 'Position', pos + [2*dx 150 2*dx 150], 'Unit', 'rad/s');
    add_block('simulink/Sinks/Out1', named(sub, 'T2'),  'Position', pos + [3*dx 95 3*dx 75]);
    add_block('simulink/Sinks/Out1', named(sub, 'T2'''), 'Position', pos + [3*dx 155 3*dx 135]);

    % --- wiring: link 1 frame -> offset -> hinge 2 -> link 2 ----------------
    add_line(sub, pj.RConn(1), ports(tr).LConn(1), 'autorouting', 'on');
    add_line(sub, ports(tr).RConn(1), ports(rj2).LConn(1), 'autorouting', 'on');
    add_line(sub, ports(rj2).RConn(1), ports(l2).LConn(1), 'autorouting', 'on');
    add_line(sub, ports(rj2).RConn(2), ports(cq).LConn(1), 'autorouting', 'on');
    add_line(sub, ports(rj2).RConn(3), ports(cw).LConn(1), 'autorouting', 'on');
    add_line(sub, ports(cq).Outport(1), ports(named(sub, 'T2')).Inport(1), 'autorouting', 'on');
    add_line(sub, ports(cw).Outport(1), ports(named(sub, 'T2''')).Inport(1), 'autorouting', 'on');

    configure_plant(mdl, p, rj1, rj2);
    set_param(mdl, 'InitFcn', '', 'PostLoadFcn', '');
    save_system(mdl, file);
    fprintf('Built %s\n', file);
end

function tip = tip_in_link_frame(file, mdl, L1)
% Orientation of the first link's frame in the world, at q1 = 0, from a
% Transform Sensor in a throw-away copy; then down*L1 in that frame.
    tmp = 'dpend_tip_tmp'; tfile = fullfile(tempdir, [tmp '.slx']);
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    copyfile(file, tfile, 'f');                    % copy of the model as copied, unchanged
    load_system(tfile);
    c = onCleanup(@() close_tmp(tmp, tfile));
    set_param(tmp, 'InitFcn', '', 'PostLoadFcn', '');
    sub = [tmp '/Pendulum'];
    rj1 = blocks_of(sub, 'sm_lib/Joints/Revolute Joint'); rj1 = rj1{1};
    wf  = blocks_of(sub, 'sm_lib/Frames and Transforms/World Frame'); wf = wf{1};
    mc  = blocks_of(sub, 'sm_lib/Utilities/Mechanism Configuration'); mc = mc{1};
    gv  = str2num(get_param(mc, 'GravityVector')); %#ok<ST2NM>
    set_param(rj1, 'PositionTargetValue', '0', 'PositionTargetValueUnits', 'deg');

    ts = [sub '/TipSensor'];
    add_block('sm_lib/Frames and Transforms/Transform Sensor', ts, 'SenseR', 'on');
    add_line(sub, ports(wf).RConn(1), ports(ts).LConn(1), 'autorouting', 'on');      % base = world
    add_line(sub, ports(rj1).RConn(1), ports(ts).RConn(1), 'autorouting', 'on');     % follower = link 1
    conv = [sub '/TipConv'];
    add_block('nesl_utility/PS-Simulink Converter', conv);
    pts = ports(ts);
    add_line(sub, pts.RConn(2), ports(conv).LConn(1), 'autorouting', 'on');
    add_block('simulink/Sinks/To Workspace', [sub '/TipLog'], 'VariableName', 'R_tip', ...
        'SaveFormat', 'Array');
    add_line(sub, [get_param(conv, 'Name') '/1'], 'TipLog/1');

    % strip the top level so nothing else runs
    l = find_system(tmp, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'); delete_line(l);
    b = find_system(tmp, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(b), if ~strcmp(b{i}, sub), delete_block(b{i}); end, end
    add_block('simulink/Sources/Constant', [tmp '/u0'], 'Value', '0');
    add_line(tmp, 'u0/1', 'Pendulum/1');
    set_param(tmp, 'StopTime', '0', 'ReturnWorkspaceOutputs', 'on');
    so = sim(tmp);
    R = so.R_tip;                                  % 3x3 (x N) matrix signal, or N x 9
    if size(R, 2) == 9, R = reshape(R(1, :), 3, 3); else, R = R(:, :, 1); end   % world <- link 1
    down = gv(:)/norm(gv);
    tip = R'*down*L1;
end

function close_tmp(tmp, tfile)
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    if exist(tfile, 'file'), delete(tfile); end
end

% ---------------------------------------------------------------------
function configure_plant(mdl, p, rj1, rj2)
    sub = [mdl '/Pendulum'];
    pj  = blocks_of(sub, 'sm_lib/Joints/Prismatic Joint'); pj = pj{1};
    n = @(v) num2str(v, 8);
    set_param(pj, 'DampingCoefficient', n(p.b0), 'DampingCoefficientUnits', 'N/(m/s)', ...
        'LowerLimitBound', n(-p.x_max), 'UpperLimitBound', n(p.x_max));
    % hinge 1 starts near upright (180 deg from its hanging zero), hinge 2 straight
    set_param(rj1, 'DampingCoefficient', n(p.b1), 'DampingCoefficientUnits', 'N*m/(rad/s)', ...
        'PositionTargetValue', '178', 'PositionTargetValueUnits', 'deg');
    set_param(rj2, 'DampingCoefficient', n(p.b2), 'DampingCoefficientUnits', 'N*m/(rad/s)', ...
        'LowerLimitSpecify', 'off', 'UpperLimitSpecify', 'off', ...
        'PositionTargetSpecify', 'on', 'PositionTargetValue', '0', ...
        'PositionTargetValueUnits', 'deg', 'PositionTargetPriority', 'High', ...
        'VelocityTargetSpecify', 'on', 'VelocityTargetValue', '0', ...
        'VelocityTargetValueUnits', 'deg/s', 'VelocityTargetPriority', 'High');
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'MaxStep', '1e-3', 'RelTol', '1e-5', 'AbsTol', 'auto', 'StopTime', '6');
end

% =====================================================================
%  identify
% =====================================================================
function p = identify(file, p0)
    tmp = 'dpend_ident_tmp'; tfile = fullfile(tempdir, [tmp '.slx']);
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    copyfile(file, tfile, 'f'); load_system(tfile);
    c = onCleanup(@() close_tmp(tmp, tfile));
    set_param(tmp, 'InitFcn', '', 'PostLoadFcn', '');

    sub = [tmp '/Pendulum'];
    pj  = blocks_of(sub, 'sm_lib/Joints/Prismatic Joint'); pj = pj{1};
    rj1 = blocks_of(sub, 'sm_lib/Joints/Revolute Joint');
    rj2 = named(sub, 'Revolute Joint2');
    rj1 = rj1{~strcmp(rj1, rj2)};
    mc  = blocks_of(sub, 'sm_lib/Utilities/Mechanism Configuration');
    g   = norm(str2num(get_param(mc{1}, 'GravityVector'))); %#ok<ST2NM>
    b0 = str2double(get_param(pj, 'DampingCoefficient'));
    b1 = str2double(get_param(rj1, 'DampingCoefficient'));
    b2 = str2double(get_param(rj2, 'DampingCoefficient'));

    l = find_system(tmp, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'); delete_line(l);
    b = find_system(tmp, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(b), if ~strcmp(b{i}, sub), delete_block(b{i}); end, end
    set_param(pj, 'LowerLimitSpecify', 'off', 'UpperLimitSpecify', 'off');
    set_param(rj1, 'PositionTargetValue', '15', 'PositionTargetValueUnits', 'deg');
    set_param(rj2, 'PositionTargetValue', '-10', 'PositionTargetValueUnits', 'deg');

    % chirp through both swing modes of the hanging double pendulum
    T = 12; tu = (0:1e-4:T)';
    f = 0.3 + (4.0 - 0.3)*tu/T;
    u = 0.012*sin(2*pi*cumsum(f)*1e-4);
    assignin('base', 'dpend_u_id', [tu u]);
    add_block('simulink/Sources/From Workspace', [tmp '/u'], 'VariableName', 'dpend_u_id', ...
        'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
    add_block('simulink/Signal Routing/Mux', [tmp '/mux'], 'Inputs', '7');
    add_block('simulink/Sinks/To Workspace', [tmp '/log'], 'VariableName', 'y_id', ...
        'SaveFormat', 'Array', 'SampleTime', '1e-3');
    add_line(tmp, 'u/1', 'Pendulum/1');
    for k = 1:6, add_line(tmp, sprintf('Pendulum/%d', k), sprintf('mux/%d', k)); end
    add_line(tmp, 'u/1', 'mux/7');  add_line(tmp, 'mux/1', 'log/1');
    set_param(tmp, 'StopTime', num2str(T), 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'MaxStep', '1e-3', 'RelTol', '1e-7', 'AbsTol', '1e-9', 'ReturnWorkspaceOutputs', 'on');
    so = sim(tmp);
    Y = so.y_id; dt = 1e-3;
    x = Y(:,1); v = Y(:,2); q1 = Y(:,3); w1s = Y(:,4); q2 = Y(:,5); w2s = Y(:,6); U = Y(:,7);
    k = (3:size(Y,1)-2)';
    a   = (v(k+1) - v(k-1))/(2*dt);
    al1 = (w1s(k+1) - w1s(k-1))/(2*dt);
    al2 = (w2s(k+1) - w2s(k-1))/(2*dt);

    best = inf;
    for s1 = [1 -1]
        for s2 = [1 -1]
            th1 = s1*q1(k) + pi;          w1 = s1*w1s(k);          d1 = s1*al1;
            th2 = th1 + s2*q2(k);         w2 = w1 + s2*w2s(k);     d2 = d1 + s2*al2;
            [Mr, yr] = regressor(th1, th2, w1, w2, a, d1, d2, U(k), v(k), b0, b1, b2, g);
            theta = Mr\yr;                % [A B1 B2 C1 C2 D]
            e = norm(Mr*theta - yr)/norm(yr);
            if e < best, best = e; sg = [s1 s2]; g6 = theta'; end
        end
    end

    p = dpend_params(g6, [b0 b1 b2]);
    p.g = g; p.u_max = p0.u_max; p.x_max = p0.x_max; p.v_max = p0.v_max;
    p.th_sign = sg(1); p.th_offset = pi; p.th2_sign = sg(2);
    p.L1 = p0.L1; p.L2_draw = p0.L2_draw;

    fprintf('\n=== Double pendulum measured from DoublePendulum.slx ===\n');
    nm = {'A', 'B1', 'B2', 'C1', 'C2', 'D'};
    g0 = [p0.A p0.B1 p0.B2 p0.C1 p0.C2 p0.D];
    for i = 1:6
        fprintf('  %-3s %.6e   (CAD %.6e, %+.2f %%)\n', nm{i}, g6(i), g0(i), 100*(g6(i)/g0(i) - 1));
    end
    fprintf('  angles: th1 = %+d q1 + pi,  th2 = th1 %+d q2\n', sg);
    fprintf('  fit residual %.1e (relative)\n\n', best);
    evalin('base', 'clear dpend_u_id');
end

function [Mr, yr] = regressor(th1, th2, w1, w2, a, d1, d2, u, v, b0, b1, b2, g)
% dpend_model's three equations, written as  Mr * [A B1 B2 C1 C2 D]' = yr.
    s1 = sin(th1); c1 = cos(th1); s2 = sin(th2); c2 = cos(th2);
    s12 = sin(th1 - th2); c12 = cos(th1 - th2); Z = zeros(size(a));
    M1 = [a, c1.*d1 - s1.*w1.^2, c2.*d2 - s2.*w2.^2, Z, Z, Z];
    y1 = u - b0*v;
    M2 = [Z, c1.*a - g*s1, Z, d1, Z, c12.*d2 + s12.*w2.^2];
    y2 = -b1*w1 + b2*(w2 - w1);
    M3 = [Z, Z, c2.*a - g*s2, Z, d2, c12.*d1 - s12.*w1.^2];
    y3 = -b2*(w2 - w1);
    w = [1, norm(M1, 'fro')/norm(M2, 'fro'), norm(M1, 'fro')/norm(M3, 'fro')];
    Mr = [M1; w(2)*M2; w(3)*M3];  yr = [y1; w(2)*y2; w(3)*y3];
end

% =====================================================================
%  install / run
% =====================================================================
function install(mdl, S, p, sdir)
    l = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'); delete_line(l);
    b = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
    for i = 1:numel(b), if ~strcmp(b{i}, [mdl '/Pendulum']), delete_block(b{i}); end, end
    set_param([mdl '/Pendulum'], 'Position', [420 60 560 280]);

    add_block('simulink/Signal Routing/Mux', [mdl '/Sensors'], 'Inputs', '6', ...
        'Position', [620 75 625 265], 'ShowName', 'off');
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sample'], 'SampleTime', 'S.Ts', ...
        'Position', [660 150 695 190]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Controller'], ...
        'Position', [300 130 380 210]);
    add_block('simulink/Signal Routing/Mux', [mdl '/LogMux'], 'Inputs', '2', ...
        'Position', [760 300 765 360], 'ShowName', 'off');
    add_block('simulink/Sinks/To Workspace', [mdl '/Log'], 'VariableName', 'sim_log', ...
        'SaveFormat', 'Array', 'SampleTime', 'S.Ts', 'Position', [810 315 880 345]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'NumInputPorts', '2', ...
        'Position', [810 380 850 440]);

    ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Controller']);
    ch.Script = sprintf([ ...
        'function F = Controller(y, S)\n' ...
        '%% y = [x v q1 w1 q2 w2] from the plant, sampled every S.Ts.\n' ...
        '%% The control law is dpend_ctrl.m -- the same code dpend_sim runs.\n' ...
        'persistent xp\n' ...
        'th1 = S.th_sign*y(3) + S.th_offset;  w1 = S.th_sign*y(4);\n' ...
        'z = [y(1); th1; th1 + S.th2_sign*y(5); y(2); w1; w1 + S.th2_sign*y(6)];\n' ...
        'if isempty(xp), xp = [z(1:3); 0; 0; 0]; end\n' ...
        '%% with the filter dpend_ctrl reads only z(1:3), the encoders\n' ...
        '[F, xp] = dpend_ctrl(z, xp, S);\n']);
    d = find(ch, '-isa', 'Stateflow.Data', 'Name', 'S');  d.Scope = 'Parameter';

    for k = 1:6, add_line(mdl, sprintf('Pendulum/%d', k), sprintf('Sensors/%d', k)); end
    add_line(mdl, 'Sensors/1', 'Sample/1');
    add_line(mdl, 'Sample/1', 'Controller/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Pendulum/1', 'autorouting', 'on');
    add_line(mdl, 'Sample/1', 'LogMux/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'LogMux/2', 'autorouting', 'on');
    add_line(mdl, 'LogMux/1', 'Log/1');
    add_line(mdl, 'Sample/1', 'Scope/1', 'autorouting', 'on');
    add_line(mdl, 'Controller/1', 'Scope/2', 'autorouting', 'on');

    save(fullfile(sdir, 'dpend_S.mat'), 'S', 'p');
    set_param(mdl, 'PostLoadFcn', sprintf([ ...
        'dpend_dir = fileparts(get_param(bdroot, ''FileName''));\n' ...
        'addpath(fullfile(dpend_dir, ''..'', ''Matlab''), fullfile(dpend_dir, ''..''));\n' ...
        'clear dpend_dir']));
    set_param(mdl, 'InitFcn', sprintf([ ...
        'dpend_dir = fileparts(get_param(bdroot, ''FileName''));\n' ...
        'addpath(fullfile(dpend_dir, ''..'', ''Matlab''));\n' ...
        'if ~exist(''S'', ''var'') || ~isstruct(S) || ~isfield(S, ''Cy'')\n' ...
        '    load(fullfile(dpend_dir, ''dpend_S.mat''), ''S'');\n' ...
        'end\n' ...
        'clear dpend_dir']));
    set_param(mdl, 'ReturnWorkspaceOutputs', 'on', 'StopTime', '6');
end

function r = run_model(mdl, S, p, tilt, video, done)
    if nargin < 4 || isempty(tilt), tilt = [2 2]; end
    if isscalar(tilt), tilt = [tilt tilt]; end
    if nargin < 5, video = ''; end
    if nargin < 6, done = []; end
    sub = [mdl '/Pendulum'];
    rj2 = named(sub, 'Revolute Joint2');
    rj1 = blocks_of(sub, 'sm_lib/Joints/Revolute Joint'); rj1 = rj1{~strcmp(rj1, rj2)};
    q1 = (tilt(1) - 180)/p.th_sign;               % so that th1 = tilt(1)
    q2 = (tilt(2) - tilt(1))/p.th2_sign;          % and th2 = tilt(2)
    old1 = get_param(rj1, 'PositionTargetValue'); old2 = get_param(rj2, 'PositionTargetValue');
    dirty = get_param(mdl, 'Dirty');
    hadS = evalin('base', 'exist(''S'', ''var'')');
    if hadS, S0 = evalin('base', 'S'); else, S0 = []; end
    set_param(rj1, 'PositionTargetValue', num2str(q1, 10));
    set_param(rj2, 'PositionTargetValue', num2str(q2, 10));
    assignin('base', 'S', S);
    c = onCleanup(@() restore_run(mdl, rj1, rj2, old1, old2, dirty, hadS, S0));

    if ~isempty(video)
        set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on');
        sm_view_box(mdl, [-0.35 0.35 -0.08 0.80]);   % some rail, both links upright
    end
    so = sim(mdl, 'StopTime', '6');
    if ~isempty(video)
        sm_video(mdl, video, done);                % finishes once MATLAB is idle
    end
    L = so.sim_log;                                % [x v q1 w1 q2 w2 F]
    th1 = p.th_sign*L(:,3) + p.th_offset;  w1 = p.th_sign*L(:,4);
    r.t = (0:size(L,1)-1)'*S.Ts;
    r.Z = [L(:,1), th1, th1 + p.th2_sign*L(:,5), L(:,2), w1, w1 + p.th2_sign*L(:,6)];
    r.U = L(:,7);
    r = dpend_sim(S, p, r);
    r.source = 'Simscape';
end

function restore_run(mdl, rj1, rj2, old1, old2, dirty, hadS, S0)
    set_param(rj1, 'PositionTargetValue', old1);
    set_param(rj2, 'PositionTargetValue', old2);
    set_param(mdl, 'Dirty', dirty);
    if hadS, assignin('base', 'S', S0); else, evalin('base', 'clear S'); end
end
