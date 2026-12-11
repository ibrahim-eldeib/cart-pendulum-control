function pend_animate(r, p, varargin)
% PEND_ANIMATE  Play a cart-pendulum run on screen.
%
%   pend_animate(r, p)
%   pend_animate(r, p, 'name', value, ...)
%
%   r  a run from pend_sim, or from pend_simscape('run', ...) -- same format:
%      r.t, r.Z = [x th xd thd], and optionally r.U (force), r.M (mode)
%   p  plant struct from pend_params (limits, and the rod length to draw)
%
%   Options
%     'title'   text above the animation                          ('')
%     'speed'   playback rate, 1 = real time                       (1)
%     'fps'     frames drawn per second of wall-clock time         (30)
%     'trace'   fading path of the rod tip                         (true)
%     'strips'  live angle / speed / force strip charts            (true)
%     'gif'     file name: also write the animation as a GIF       ('')
%     'video'   file name: also write an MPEG-4 video (VideoWriter) ('')
%
%   ON SCREEN. The machine to scale: the cart on its rail with red end stops
%   at +-x_max, the rod (length 1.5 C/B, a uniform rod pivoted at its end,
%   with its centre of mass marked) and the angle from upright. The orange
%   arrow is the force, full length = u_max, red while saturated -- the one
%   thing most worth watching. The blue arrow is the cart velocity against
%   v_max. The rod is navy while the pump has it and green once the balance
%   controller has caught it. Below, three strips -- tilt, cart speed,
%   force -- show the run so far, with the limits shaded.
%
%   Plain handle graphics (XData/YData + drawnow): no toolbox, and every
%   frame is paced so playback runs at 'speed' x real time whatever the
%   integration step was.

    opt = struct('title', '', 'speed', 1.0, 'fps', 30, 'trace', true, ...
                 'strips', true, 'gif', '', 'video', '');
    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        if ~isfield(opt, key)
            error('pend_animate: unknown option "%s"', varargin{i});
        end
        opt.(key) = varargin{i+1};
    end

    t = r.t(:); Z = r.Z;
    U = []; if isfield(r, 'U'), U = r.U(:); end
    Md = []; if isfield(r, 'M'), Md = r.M(:); end
    has_u = ~isempty(U);

    dt = t(2) - t(1);
    stride = max(1, round(opt.speed/(opt.fps*dt)));
    frames = 1:stride:numel(t);
    if frames(end) ~= numel(t), frames(end+1) = numel(t); end
    wall_per_frame = stride*dt/opt.speed;

    % ---- palette -------------------------------------------------------
    c.bg    = [1.00 1.00 1.00];
    c.panel = [0.968 0.972 0.978];
    c.ink   = [0.12 0.16 0.23];
    c.grey  = [0.58 0.62 0.70];
    c.faint = [0.88 0.90 0.93];
    c.rod   = [0.11 0.23 0.37];      % navy: swing-up
    c.catch = [0.08 0.49 0.24];      % green: balance has it
    c.force = [0.92 0.36 0.06];
    c.sat   = [0.86 0.15 0.15];
    c.vel   = [0.15 0.39 0.85];
    c.band  = [0.99 0.89 0.89];
    c.cart  = [0.80 0.84 0.89];
    c.cartE = [0.32 0.37 0.44];
    c.rail  = [0.42 0.46 0.52];
    c.wheel = [0.28 0.32 0.38];

    % ---- geometry (metres) ---------------------------------------------
    L   = p.L_draw;
    rw  = 0.018;                   % wheel radius
    cw  = 0.140; ch = 0.060;       % cart body
    cy0 = 2*rw;
    pivot_y = cy0 + ch;
    wrod = 0.014;                  % rod width

    % frame the view on where the rod tip actually goes
    tipx_all = Z(:,1) + L*sin(Z(:,2));
    tipy_all = pivot_y + L*cos(Z(:,2));
    xlo = min([min(Z(:,1)) - 0.5*cw; tipx_all; -p.x_max]) - 0.10;
    xhi = max([max(Z(:,1)) + 0.5*cw; tipx_all;  p.x_max]) + 0.10;
    xl = [xlo, xhi];
    yl = [min(-0.16, min(tipy_all) - 0.10), max(pivot_y + L, max(tipy_all)) + 0.10];

    nstrip = 2 + double(has_u);
    if ~opt.strips, nstrip = 0; end

    % ---- figure and axes ------------------------------------------------
    figw = 1000; figh = 720;
    fig = figure('Color', c.bg, 'Name', 'cart-pendulum', ...
                 'NumberTitle', 'off', 'Position', [90 50 figw figh]);
    if nstrip > 0
        hmain = 0.50; ybase = 0.055;
        hstrip = (0.945 - hmain - 0.06 - ybase)/nstrip;
        pos = [0.055, ybase + nstrip*hstrip + 0.06, 0.90, hmain];
    else
        pos = [0.055 0.08 0.90 0.85];
    end

    % equal aspect: size the axes box to the scene, centre it
    wfrac = (diff(xl)/diff(yl)) * (pos(4)*figh) / figw;
    if wfrac <= 0.90
        pos(3) = wfrac; pos(1) = (1 - wfrac)/2;
    else
        need = diff(xl) / ((pos(3)*figw)/(pos(4)*figh));
        yl = [yl(1), yl(1) + need];
    end

    ax = axes('Parent', fig, 'Position', pos);
    hold(ax, 'on'); daspect(ax, [1 1 1]);
    xlim(ax, xl); ylim(ax, yl);
    set(ax, 'Color', c.bg, 'XColor', c.grey, 'YColor', c.grey, ...
            'Box', 'off', 'TickDir', 'out', 'FontSize', 9, 'Layer', 'top');
    xlabel(ax, 'x (m)');
    if ~isempty(opt.title)
        title(ax, opt.title, 'Color', c.ink, 'FontSize', 12, 'FontWeight', 'bold');
    end

    % ---- static scenery --------------------------------------------------
    gy = yl(1) + 0.04;
    patch('Parent', ax, 'XData', [xl(1) xl(2) xl(2) xl(1)], ...
          'YData', [yl(1) yl(1) gy gy], 'FaceColor', c.panel, 'EdgeColor', 'none');
    for gx = xl(1):0.04:xl(2)
        plot(ax, [gx gx+0.025], [gy yl(1)+0.006], '-', 'Color', c.faint, 'LineWidth', 0.9);
    end
    plot(ax, xl, [gy gy], '-', 'Color', c.grey, 'LineWidth', 1.1);
    for sx0 = [xl(1)+0.06, xl(2)-0.06]
        patch('Parent', ax, 'XData', sx0 + [-0.015 0.015 0.015 -0.015], ...
              'YData', [gy gy -0.010 -0.010], ...
              'FaceColor', c.faint, 'EdgeColor', c.grey, 'LineWidth', 0.8);
    end
    patch('Parent', ax, 'XData', [xl(1) xl(2) xl(2) xl(1)], ...
          'YData', [-0.010 -0.010 0.003 0.003], 'FaceColor', c.rail, 'EdgeColor', 'none');
    for s = [-1 1]                                   % end stops at +-x_max
        xs = s*(p.x_max + 0.5*cw);
        patch('Parent', ax, 'XData', xs + [-0.008 0.008 0.008 -0.008], ...
              'YData', [0 0 0.09 0.09], 'FaceColor', c.sat, 'EdgeColor', 'none');
        text(xs, 0.11, sprintf('%+.2f m', s*p.x_max), 'Parent', ax, ...
             'Color', c.sat, 'FontSize', 8, 'HorizontalAlignment', 'center');
    end

    % ---- moving objects --------------------------------------------------
    ntr = 26;
    h_tr = zeros(1, ntr);
    for i = 1:ntr
        f = i/ntr;
        h_tr(i) = plot(ax, NaN, NaN, '-', 'Color', c.faint + f*(c.rod - c.faint)*0.55, ...
                       'LineWidth', 0.8 + 1.6*f);
    end
    tipx = NaN(1, ntr+1); tipy = NaN(1, ntr+1);

    h_ref  = plot(ax, NaN, NaN, ':', 'Color', c.grey, 'LineWidth', 1.1);
    h_arc  = plot(ax, NaN, NaN, '-', 'Color', c.grey, 'LineWidth', 1.1);
    h_atxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.grey, 'FontSize', 9);
    h_vel  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, 'FaceColor', c.vel, 'EdgeColor', 'none');
    h_vtxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.vel, 'FontSize', 8, ...
                  'HorizontalAlignment', 'center');
    h_cart = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.cart, 'EdgeColor', c.cartE, 'LineWidth', 1.4);
    h_wh = zeros(1,2); h_sp = zeros(1,2);
    for i = 1:2
        h_wh(i) = patch('Parent', ax, 'XData', NaN, 'YData', NaN, 'FaceColor', c.wheel, 'EdgeColor', 'none');
        h_sp(i) = plot(ax, NaN, NaN, '-', 'Color', c.cart, 'LineWidth', 1.2);
    end
    h_frc  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, 'FaceColor', c.force, 'EdgeColor', 'none');
    h_ftxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.force, 'FontSize', 8, ...
                  'HorizontalAlignment', 'center');
    h_rod  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, 'FaceColor', c.rod, 'EdgeColor', 'none');
    h_com  = plot(ax, NaN, NaN, 'o', 'MarkerSize', 5, 'MarkerFaceColor', [1 1 1], ...
                  'MarkerEdgeColor', 'none');
    h_piv  = plot(ax, NaN, NaN, 'o', 'MarkerSize', 6, 'MarkerFaceColor', [0.20 0.24 0.30], ...
                  'MarkerEdgeColor', 'none');

    % ---- strip charts ----------------------------------------------------
    thw_all = mod(Z(:,2) + pi, 2*pi) - pi;
    h_done = zeros(1, nstrip); h_now = zeros(1, nstrip); h_cur = zeros(1, nstrip);
    thd_deg = rad2deg(thw_all);
    thd_deg([false; abs(diff(thd_deg)) > 180]) = NaN;   % break the line at +-180
    sdata = {thd_deg, Z(:,3)};
    if has_u, sdata{3} = U; end
    if nstrip > 0
        slab = {'\theta (deg)', 'v (m/s)'};
        slim = {[], p.v_max};
        scol = {c.rod, c.vel};
        if has_u, slab{3} = 'F (N)'; slim{3} = p.u_max; scol{3} = c.force; end
        for i = 1:nstrip
            sx = axes('Parent', fig, 'Position', ...
                [0.075, ybase + (nstrip-i)*hstrip, 0.885, hstrip*0.80]);
            hold(sx, 'on');
            d = sdata{i}; lo = min(d); hi = max(d); pad = 0.18*max(hi-lo, eps);
            ylo = lo - pad; yhi = hi + pad;
            if ~isempty(slim{i})
                ylo = min(ylo, -1.28*slim{i}); yhi = max(yhi, 1.28*slim{i});
                for s = [-1 1]
                    if s > 0, yy = [slim{i} yhi]; else, yy = [ylo -slim{i}]; end
                    patch('Parent', sx, 'XData', [t(1) t(end) t(end) t(1)], ...
                          'YData', [yy(1) yy(1) yy(2) yy(2)], 'FaceColor', c.band, 'EdgeColor', 'none');
                    plot(sx, [t(1) t(end)], [s*slim{i} s*slim{i}], '--', 'Color', c.sat, 'LineWidth', 1.0);
                end
            end
            plot(sx, t, d, '-', 'Color', c.faint, 'LineWidth', 1.2);
            h_done(i) = plot(sx, NaN, NaN, '-', 'Color', scol{i}, 'LineWidth', 1.7);
            h_cur(i)  = plot(sx, [NaN NaN], [ylo yhi], '-', 'Color', c.grey, 'LineWidth', 0.8);
            h_now(i)  = plot(sx, NaN, NaN, 'o', 'MarkerSize', 5, 'MarkerFaceColor', scol{i}, ...
                             'MarkerEdgeColor', 'none');
            xlim(sx, [t(1) t(end)]); ylim(sx, [ylo yhi]);
            set(sx, 'Color', c.bg, 'XColor', c.grey, 'YColor', c.grey, ...
                    'Box', 'off', 'TickDir', 'out', 'FontSize', 8, 'Layer', 'top');
            ylabel(sx, slab{i}, 'Color', c.ink, 'FontSize', 9);
            if i < nstrip, set(sx, 'XTickLabel', []); else, xlabel(sx, 'time (s)'); end
        end
    end

    % ---- readouts, in figure coordinates ---------------------------------
    axh = axes('Parent', fig, 'Position', [0 0 1 1], 'XLim', [0 1], 'YLim', [0 1], 'Color', 'none');
    hold(axh, 'on'); set(axh, 'Visible', 'off');
    nline = 4 + double(has_u);
    hw = 0.165; hh = 0.030*nline + 0.022; hx = 0.018; hy = 0.972;
    patch('Parent', axh, 'XData', [hx hx+hw hx+hw hx], 'YData', [hy hy hy-hh hy-hh], ...
          'FaceColor', c.panel, 'EdgeColor', c.faint, 'LineWidth', 1.0);
    h_txt = text(hx + 0.014, hy - 0.016, '', 'Parent', axh, 'FontSize', 10, ...
                 'FontName', 'FixedWidth', 'Color', c.ink, 'VerticalAlignment', 'top');
    bw = 0.165; bh = 0.034; bx = 1 - 0.018 - bw; by = 0.972;
    h_badge = patch('Parent', axh, 'XData', [bx bx+bw bx+bw bx], 'YData', [by by by-bh by-bh], ...
                    'FaceColor', c.rod, 'EdgeColor', 'none');
    h_btxt = text(bx + bw/2, by - bh/2, '', 'Parent', axh, 'Color', [1 1 1], 'FontSize', 9, ...
                  'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
    if isempty(Md)
        set(h_badge, 'Visible', 'off'); set(h_btxt, 'Visible', 'off');
    end

    % ---- play -------------------------------------------------------------
    vw = [];
    if ~isempty(opt.video)
        vw = VideoWriter(opt.video, 'MPEG-4');
        vw.FrameRate = round(1/wall_per_frame); vw.Quality = 95; open(vw);
    end
    for f = 1:numel(frames)
        k = frames(f);
        if ~ishandle(fig), return; end
        tic;
        x = Z(k,1); th = Z(k,2); v = Z(k,3);
        px = x; py = pivot_y;
        dv = [sin(th), cos(th)];             % along the rod, pivot -> tip
        nv = [cos(th), -sin(th)];            % across it
        ex = px + L*dv(1); ey = py + L*dv(2);

        [cxv, cyv] = roundrect(x - cw/2, cy0, cw, ch, 0.012);
        set(h_cart, 'XData', cxv, 'YData', cyv);
        for i = 1:2
            wx = x + (2*i-3)*0.042;
            [ux, uy] = circle(wx, rw, rw, 22);
            set(h_wh(i), 'XData', ux, 'YData', uy);
            phi = -x/rw;                      % true rolling angle
            set(h_sp(i), 'XData', wx + rw*0.72*[cos(phi) -cos(phi)], ...
                         'YData', rw + rw*0.72*[sin(phi) -sin(phi)]);
        end

        hw2 = wrod/2;
        set(h_rod, 'XData', [px+nv(1)*hw2, ex+nv(1)*hw2, ex-nv(1)*hw2, px-nv(1)*hw2], ...
                   'YData', [py+nv(2)*hw2, ey+nv(2)*hw2, ey-nv(2)*hw2, py-nv(2)*hw2]);
        set(h_com, 'XData', px + 0.5*L*dv(1), 'YData', py + 0.5*L*dv(2));
        set(h_piv, 'XData', px, 'YData', py);
        in_catch = ~isempty(Md) && Md(k) > 0.5;
        set(h_rod, 'FaceColor', iff(in_catch, c.catch, c.rod));

        thw = mod(th + pi, 2*pi) - pi;
        set(h_ref, 'XData', [px px], 'YData', [py py + 0.6*L]);
        aa = linspace(0, thw, 24); ra = 0.12;
        set(h_arc, 'XData', px + ra*sin(aa), 'YData', py + ra*cos(aa));
        set(h_atxt, 'Position', [px + 1.6*ra*sin(thw/2), py + 1.6*ra*cos(thw/2), 0], ...
                    'String', sprintf('%.0f\\circ', rad2deg(thw)));

        if has_u
            issat = abs(U(k)) >= 0.999*p.u_max;
            a = 0.9*cw*U(k)/p.u_max;
            [axv, ayv] = arrow(x, cy0 + ch/2, a, 0.018);
            set(h_frc, 'XData', axv, 'YData', ayv, 'FaceColor', iff(issat, c.sat, c.force));
            set(h_ftxt, 'Position', [x + 0.6*a, cy0 + ch + 0.03, 0], ...
                        'String', iff(abs(a) > 0.02, 'F', ''), 'Color', iff(issat, c.sat, c.force));
        end

        vs = 0.9*cw*v/max(p.v_max, eps);
        [axv, ayv] = arrow(x, -0.040, vs, 0.014);
        set(h_vel, 'XData', axv, 'YData', ayv);
        set(h_vtxt, 'Position', [x + 0.6*vs, -0.075, 0], 'String', iff(abs(vs) > 0.02, 'v', ''));

        if opt.trace
            tipx = [tipx(2:end), ex]; tipy = [tipy(2:end), ey];
            for i = 1:ntr
                set(h_tr(i), 'XData', tipx(i:i+1), 'YData', tipy(i:i+1));
            end
        end

        lbl = { sprintf('t      %6.2f s', t(k)), ...
                sprintf('theta  %+6.1f deg', rad2deg(thw)), ...
                sprintf('x      %+6.3f m', x), ...
                sprintf('v      %+6.3f m/s', v) };
        if has_u
            lbl{end+1} = sprintf('F      %+6.3f N%s', U(k), iff(abs(U(k)) >= 0.999*p.u_max, '  SAT', ''));
        end
        set(h_txt, 'String', lbl);
        if ~isempty(Md)
            set(h_badge, 'FaceColor', iff(in_catch, c.catch, c.rod));
            set(h_btxt,  'String',    iff(in_catch, 'BALANCE (LQR)', 'SWING-UP'));
        end

        for i = 1:nstrip
            dd = sdata{i};
            set(h_done(i), 'XData', t(1:k), 'YData', dd(1:k));
            set(h_now(i),  'XData', t(k),   'YData', dd(k));
            set(h_cur(i),  'XData', [t(k) t(k)]);
        end

        drawnow;
        if ~isempty(vw), writeVideo(vw, getframe(fig)); end
        if ~isempty(opt.gif)
            [im, cm] = rgb2ind(frame2im(getframe(fig)), 128);
            if f == 1
                imwrite(im, cm, opt.gif, 'gif', 'LoopCount', inf, 'DelayTime', wall_per_frame);
            else
                imwrite(im, cm, opt.gif, 'gif', 'WriteMode', 'append', 'DelayTime', wall_per_frame);
            end
        elseif isempty(vw)
            rest = wall_per_frame - toc;
            if rest > 0, pause(rest); end
        end
    end
    if ~isempty(vw), close(vw); end
end

% =====================================================================
function [xv, yv] = roundrect(x0, y0, w, h, r)
    r = min(r, 0.5*min(w,h));
    a = linspace(0, pi/2, 7);
    xv = [x0+w-r + r*cos(a),  x0+r - r*sin(a),  x0+r - r*cos(a),  x0+w-r + r*sin(a)];
    yv = [y0+h-r + r*sin(a),  y0+h-r + r*cos(a),  y0+r - r*sin(a),  y0+r - r*cos(a)];
end

function [xv, yv] = circle(xc, yc, r, n)
    a = linspace(0, 2*pi, n);
    xv = xc + r*cos(a); yv = yc + r*sin(a);
end

function [xv, yv] = arrow(x0, y0, len, w)
% Horizontal arrow from (x0,y0), signed length len, shaft width w.
    if abs(len) < 1e-6, xv = NaN; yv = NaN; return; end
    s  = sign(len);
    hl = min(abs(len), 0.035);
    sl = abs(len) - hl;
    xv = x0 + s*[0, sl, sl, sl+hl, sl, sl, 0];
    yv = y0 +   [w/2, w/2, w, 0, -w, -w/2, -w/2];
end

function out = iff(c, a, b)
    if c, out = a; else, out = b; end
end
