function sm_view_box(mdl, box)
% SM_VIEW_BOX  Make the Mechanics Explorer frame the whole motion, for videos.
%
%   sm_view_box(mdl, [xmin xmax zmin zmax])
%
%   The Mechanics Explorer fits its camera to the machine as it stands at
%   t = 0 and keeps that view, so a pendulum that starts hanging leaves the
%   picture when it swings up, and the cart leaves it when it travels. There
%   is no command to set the camera, so this pins four tiny white spheres to
%   the world frame at the corners of the box (m, world x along the rail,
%   world z up); the fitted view then contains the box.
%
%   The camera also looks along world y, which is where the rail points in
%   the models, so the swing plane is seen edge-on. This turns the whole
%   mechanism 90 deg about the vertical (world z, the gravity axis) so the
%   rail runs along world x: the Rigid Transform after the World Frame,
%   -X 90 deg, becomes Rz(-90)*Rx(-90) = 120 deg about [-1 1 -1].
%   Gravity is unchanged, so are the dynamics.
%
%   The spheres are welded to the world, so the dynamics do not change.
%   Both changes are made to the LOADED model only: sm_video undoes them
%   once its video is written, and nothing here saves the model.

    sub = [mdl '/Pendulum'];
    rt = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'Block');
    ref = regexprep(get_param(rt, 'ReferenceBlock'), '\s+', ' ');
    rt = rt(strcmp(ref, 'sm_lib/Frames and Transforms/Rigid Transform') & ...
        ~contains(get_param(rt, 'Name'), 'Hinge'));          % the rail mount
    rt = rt{1};
    f = {'RotationMethod', 'RotationStandardAxis', 'RotationArbitraryAxis', 'RotationAngle', 'RotationAngleUnits'};
    old = struct();
    for k = 1:numel(f), old.(f{k}) = get_param(rt, f{k}); end
    set_param(rt, 'UserData', old);                          % sm_video puts it back
    set_param(rt, 'RotationMethod', 'ArbitraryAxis', 'RotationArbitraryAxis', '[-1 1 -1]', ...
        'RotationAngle', '120', 'RotationAngleUnits', 'deg');

    wf = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
        'ReferenceBlock', 'sm_lib/Frames and Transforms/World Frame');
    pw = get_param(wf{1}, 'PortHandles');
    pos = get_param(wf{1}, 'Position');
    corners = [box(1) box(3); box(2) box(3); box(1) box(4); box(2) box(4)];
    for i = 1:4
        tr = sprintf('%s/ViewBox T%d', sub, i);
        sp = sprintf('%s/ViewBox S%d', sub, i);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', tr, ...
            'Position', pos + [0 80*i 0 80*i], 'RotationMethod', 'None', ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', mat2str([corners(i,1) 0 corners(i,2)]), ...
            'TranslationCartesianOffsetUnits', 'm');
        add_block('sm_lib/Body Elements/Spherical Solid', sp, ...
            'Position', pos + [120 80*i 120 80*i], 'SphereRadius', '1e-3', 'SphereRadiusUnits', 'm', ...
            'GraphicDiffuseColor', '[1 1 1]');
        pt = get_param(tr, 'PortHandles');  ps = get_param(sp, 'PortHandles');
        add_line(sub, pw.RConn(1), pt.LConn(1), 'autorouting', 'on');
        pf = [ps.LConn ps.RConn];                  % the solid's one frame port
        add_line(sub, pt.RConn(1), pf(1), 'autorouting', 'on');
    end
end
