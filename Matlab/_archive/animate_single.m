function animate_single(t, Z, p, varargin)
% ANIMATE_SINGLE  Play a cart-pendulum trajectory on screen.
%
%   animate_single(t, Z, p)
%   animate_single(t, Z, p, 'name', value, ...)
%
%   t : time vector, uniformly spaced           (n+1) x 1
%   Z : state trajectory [x th xdot thdot]      (n+1) x 4
%   p : parameter struct from params_single()
%
%   Options
%     'title'  a string put above the animation                 (default '')
%     'speed'  playback rate: 1 = real time, 2 = twice as fast   (default 1)
%     'fps'    frames drawn per second of wall-clock time        (default 30)
%     'u'      force history; drives the arrow and the force     (default none)
%              strip. Length n or n+1.
%     'mode'   0/1 flag per step (0 = swing-up pump, 1 = LQR catch); colours
%              the rod and shows a badge for the active law      (default none)
%     'trace'  draw the fading path traced by the pendulum tip   (default true)
%     'strips' draw the live angle / speed / force strip charts  (default true)
%
%   WHAT IS ON SCREEN
%
%   Centre: the machine, drawn to scale. The cart runs on an elevated rail --
%   as a real rig does, so that the rod can hang below the track -- with red
%   end stops at the +-x_max travel limit where they fall inside the view. A
%   faint arc at the pivot shows theta measured from the upward vertical, and
%   the wheels turn at the true rolling rate, so cart motion reads correctly
%   even when the frame looks nearly still.
%
%   The orange arrow on the cart is the applied force, scaled so a full arrow
%   is u_max; it turns red while the actuator saturates, which is the single
%   most useful thing to watch, saturation being what ends the operating
%   envelope. The blue arrow under the cart is cart velocity, scaled the same
%   way against v_max.
%
%   Below: three strips -- tilt, cart speed, applied force -- each showing the
%   whole run in grey, the part already played in colour, and a marker at
%   "now". The speed and force strips carry shaded bands beyond their limits,
%   so a violation appears as the trace entering the band rather than as a
%   number to check afterwards.
%
%   WHY A SEPARATE FUNCTION. The trials already plot everything numerically,
%   and the numbers are what the report is built on. The animation is for what
%   the plots do not convey: that the swing-up pumps by shuffling the cart back
%   and forth at bounded speed rather than making one long run, and that a
%   recovery from a large tilt begins by driving the cart UNDER the falling
%   pendulum.
%
%   Drawn with plain handle graphics (set XData/YData + drawnow), so it runs in
%   MATLAB and in Octave, writes no files and needs no toolbox.
%
%   Only every few samples are drawn: the trials integrate at 1 ms, far finer
%   than any screen can show. The frame stride is chosen so playback runs at
%   'speed' x real time whatever the integration step.

    % ---- options -------------------------------------------------------
    opt = struct('title', '', 'speed', 1.0, 'fps', 30, 'u', [], ...
                 'mode', [], 'trace', true, 'strips', true);
    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        if ~isfield(opt, key)
            error('animate_single: unknown option "%s"', varargin{i});
        end
        opt.(key) = varargin{i+1};
    end

    t = t(:);
    dt = t(2) - t(1);
    stride = max(1, round(opt.speed/(opt.fps*dt)));
    frames = 1:stride:numel(t);
    if frames(end) ~= numel(t), frames(end+1) = numel(t); end
    wall_per_frame = stride*dt/opt.speed;      % real seconds per frame

    % pad shorter-by-one histories (the trials store u for steps, not samples)
    U  = opt.u(:);    if numel(U)  == numel(t)-1, U  = [U;  U(end)];  end
    Md = opt.mode(:); if numel(Md) == numel(t)-1, Md = [Md; Md(end)]; end
    has_u = ~isempty(U);

    % ---- palette -------------------------------------------------------
    c.bg    = [1.00 1.00 1.00];
    c.panel = [0.968 0.972 0.978];
    c.ink   = [0.12 0.16 0.23];
    c.grey  = [0.58 0.62 0.70];
    c.faint = [0.88 0.90 0.93];
    c.rod   = [0.11 0.23 0.37];      % deep navy: pumping / nominal
    c.catch = [0.08 0.49 0.24];      % green: the linear controller has it
    c.force = [0.92 0.36 0.06];      % orange: applied force
    c.sat   = [0.86 0.15 0.15];      % red: saturated, or a limit
    c.vel   = [0.15 0.39 0.85];      % blue: cart velocity
    c.band  = [0.99 0.89 0.89];      % shaded region beyond a limit
    c.cart  = [0.80 0.84 0.89];
    c.cartE = [0.32 0.37 0.44];
    c.rail  = [0.42 0.46 0.52];
    c.wheel = [0.28 0.32 0.38];

    % ---- geometry (metres) ---------------------------------------------
    L   = p.L;                     % full rod length; the bob sits at the tip
    rw  = 0.030;                   % wheel radius
    cw  = 0.230; ch = 0.110;       % cart body width and height
    cy0 = 2*rw;                    % underside of the body
    pivot_y = cy0 + ch;            % pivot: top centre of the cart
    rbob = 0.036;

    % Frame the view on where the pendulum TIP actually goes, not on the worst
    % case the rod could reach. A balancing run then fills the frame instead of
    % sitting in the middle of a stage sized for a full swing.
    tipx_all = Z(:,1) + L*sin(Z(:,2));
    tipy_all = pivot_y + L*cos(Z(:,2));
    xlo = min(min(Z(:,1)) - 0.5*cw, min(tipx_all)) - 0.22;
    xhi = max(max(Z(:,1)) + 0.5*cw, max(tipx_all)) + 0.22;
    if xhi - xlo < 1.15, m0 = (xlo+xhi)/2; xlo = m0 - 0.575; xhi = m0 + 0.575; end
    xl = [xlo, xhi];
    yl = [min(-0.26, min(tipy_all) - 0.14), max(pivot_y + L, max(tipy_all)) + 0.16];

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

    % The drawing must be equal-aspect -- a metre across has to look like a
    % metre up -- so size the axes BOX to the scene rather than stretching the
    % scene to a box it does not fit. The panel comes out as wide as the scene
    % needs and is centred; the readouts live in the margins either side.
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
    % floor, hatched, well below the rail so the rod can hang
    gy = yl(1) + 0.055;
    patch('Parent', ax, 'XData', [xl(1) xl(2) xl(2) xl(1)], ...
          'YData', [yl(1) yl(1) gy gy], 'FaceColor', c.panel, 'EdgeColor', 'none');
    for gx = xl(1):0.05:xl(2)
        plot(ax, [gx gx+0.032], [gy yl(1)+0.008], '-', 'Color', c.faint, 'LineWidth', 0.9);
    end
    plot(ax, xl, [gy gy], '-', 'Color', c.grey, 'LineWidth', 1.1);

    % the two posts that hold the rail up
    for sx0 = [xl(1)+0.10, xl(2)-0.10]
        patch('Parent', ax, 'XData', sx0 + [-0.022 0.022 0.022 -0.022], ...
              'YData', [gy gy -0.012 -0.012], ...
              'FaceColor', c.faint, 'EdgeColor', c.grey, 'LineWidth', 0.8);
    end

    % the rail itself
    patch('Parent', ax, 'XData', [xl(1) xl(2) xl(2) xl(1)], ...
          'YData', [-0.012 -0.012 0.004 0.004], ...
          'FaceColor', c.rail, 'EdgeColor', 'none');

    % physical end stops, drawn only where they fall inside the view (on a
    % short recovery the rail ends are far off screen)
    for s = [-1 1]
        if s*p.x_max > xl(1) + 0.06 && s*p.x_max < xl(2) - 0.06
            patch('Parent', ax, 'XData', s*p.x_max + [-0.013 0.013 0.013 -0.013], ...
                  'YData', [0 0 0.14 0.14], 'FaceColor', c.sat, 'EdgeColor', 'none');
            text(s*p.x_max, 0.168, sprintf('%+.1f m', s*p.x_max), 'Parent', ax, ...
                 'Color', c.sat, 'FontSize', 8, 'HorizontalAlignment', 'center');
        end
    end

    % ---- moving objects --------------------------------------------------
    % tip trail, a graded stack of short segments (oldest palest)
    ntr = 26;
    h_tr = zeros(1, ntr);
    for i = 1:ntr
        f = i/ntr;
        col = c.faint + f*(c.rod - c.faint)*0.55;
        h_tr(i) = plot(ax, NaN, NaN, '-', 'Color', col, 'LineWidth', 0.8 + 1.6*f);
    end
    tipx = NaN(1, ntr+1); tipy = NaN(1, ntr+1);

    h_ref  = plot(ax, NaN, NaN, ':', 'Color', c.grey, 'LineWidth', 1.1);
    h_arc  = plot(ax, NaN, NaN, '-', 'Color', c.grey, 'LineWidth', 1.1);
    h_atxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.grey, 'FontSize', 9);

    h_vel  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.vel, 'EdgeColor', 'none');
    h_vtxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.vel, 'FontSize', 8, ...
                  'HorizontalAlignment', 'center');
    h_cart = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.cart, 'EdgeColor', c.cartE, 'LineWidth', 1.4);
    h_wh = zeros(1,2); h_sp = zeros(1,2);
    for i = 1:2
        h_wh(i) = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                        'FaceColor', c.wheel, 'EdgeColor', 'none');
        h_sp(i) = plot(ax, NaN, NaN, '-', 'Color', c.cart, 'LineWidth', 1.2);
    end
    h_frc  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.force, 'EdgeColor', 'none');
    h_ftxt = text(xl(1), yl(1), '', 'Parent', ax, 'Color', c.force, 'FontSize', 8, ...
                  'HorizontalAlignment', 'center');
    h_rod  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.rod, 'EdgeColor', 'none');
    h_piv  = plot(ax, NaN, NaN, 'o', 'MarkerSize', 5, ...
                  'MarkerFaceColor', [0.20 0.24 0.30], 'MarkerEdgeColor', 'none');
    h_bob  = patch('Parent', ax, 'XData', NaN, 'YData', NaN, ...
                   'FaceColor', c.rod, 'EdgeColor', 'none');
    h_hl   = plot(ax, NaN, NaN, 'o', 'MarkerSize', 3.5, ...
                  'MarkerFaceColor', [1 1 1], 'MarkerEdgeColor', 'none');

    % ---- strip charts ----------------------------------------------------
    thw_all = mod(Z(:,2) + pi, 2*pi) - pi;
    h_done = zeros(1, nstrip); h_now = zeros(1, nstrip); h_cur = zeros(1, nstrip);
    sdata = {rad2deg(thw_all), Z(:,3)};
    if has_u, sdata{3} = U; end
    if nstrip > 0
        slab = {'\theta (deg)', 'v (m/s)'};
        slim = {[], p.v_max};
        scol = {c.rod, c.vel};
        if has_u, slab{3} = 'u (N)'; slim{3} = p.u_max; scol{3} = c.force; end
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
                          'YData', [yy(1) yy(1) yy(2) yy(2)], ...
                          'FaceColor', c.band, 'EdgeColor', 'none');
                    plot(sx, [t(1) t(end)], [s*slim{i} s*slim{i}], '--', ...
                         'Color', c.sat, 'LineWidth', 1.0);
                end
            end
            plot(sx, t, d, '-', 'Color', c.faint, 'LineWidth', 1.2);
            h_done(i) = plot(sx, NaN, NaN, '-', 'Color', scol{i}, 'LineWidth', 1.7);
            h_cur(i)  = plot(sx, [NaN NaN], [ylo yhi], '-', 'Color', c.grey, 'LineWidth', 0.8);
            h_now(i)  = plot(sx, NaN, NaN, 'o', 'MarkerSize', 5, ...
                             'MarkerFaceColor', scol{i}, 'MarkerEdgeColor', 'none');
            xlim(sx, [t(1) t(end)]); ylim(sx, [ylo yhi]);
            set(sx, 'Color', c.bg, 'XColor', c.grey, 'YColor', c.grey, ...
                    'Box', 'off', 'TickDir', 'out', 'FontSize', 8, 'Layer', 'top');
            ylabel(sx, slab{i}, 'Color', c.ink, 'FontSize', 9);
            if i < nstrip, set(sx, 'XTickLabel', []); else, xlabel(sx, 'time (s)'); end
        end
    end

    % ---- readouts, in FIGURE coordinates ---------------------------------
    % Placed over the whole figure rather than inside the scene, so they use
    % the margins left by the equal-aspect panel and never crowd the machine.
    axh = axes('Parent', fig, 'Position', [0 0 1 1], 'XLim', [0 1], 'YLim', [0 1], ...
               'Color', 'none');          % 'none', or it would white out the figure
    hold(axh, 'on'); set(axh, 'Visible', 'off');

    nline = 4 + double(has_u);
    hw = 0.165; hh = 0.030*nline + 0.022;
    hx = 0.018;  hy = 0.972;
    patch('Parent', axh, 'XData', [hx hx+hw hx+hw hx], ...
          'YData', [hy hy hy-hh hy-hh], ...
          'FaceColor', c.panel, 'EdgeColor', c.faint, 'LineWidth', 1.0);
    h_txt = text(hx + 0.014, hy - 0.016, '', 'Parent', axh, 'FontSize', 10, ...
                 'FontName', 'FixedWidth', 'Color', c.ink, 'VerticalAlignment', 'top');

    bw = 0.165; bh = 0.034;
    bx = 1 - 0.018 - bw; by = 0.972;
    h_badge = patch('Parent', axh, 'XData', [bx bx+bw bx+bw bx], ...
                    'YData', [by by by-bh by-bh], 'FaceColor', c.rod, 'EdgeColor', 'none');
    h_btxt = text(bx + bw/2, by - bh/2, '', 'Parent', axh, 'Color', [1 1 1], ...
                  'FontSize', 9, 'FontWeight', 'bold', ...
                  'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
    if isempty(Md)
        set(h_badge, 'Visible', 'off'); set(h_btxt, 'Visible', 'off');
    end

    % ---- play -------------------------------------------------------------
    for f = 1:numel(frames)
        k = frames(f);
        if ~ishandle(fig), return; end
        tic;

        x = Z(k,1); th = Z(k,2); v = Z(k,3);
        px = x; py = pivot_y;
        dv = [sin(th), cos(th)];             % along the rod, pivot -> tip
        nv = [cos(th), -sin(th)];            % normal to it
        bx2 = px + L*dv(1); by2 = py + L*dv(2);

        % cart, wheels, spokes
        [cxv, cyv] = roundrect(x - cw/2, cy0, cw, ch, 0.022);
        set(h_cart, 'XData', cxv, 'YData', cyv);
        for i = 1:2
            wx = x + (2*i-3)*0.068;
            [ux, uy] = circle(wx, rw, rw, 22);
            set(h_wh(i), 'XData', ux, 'YData', uy);
            phi = -x/rw;                      % true rolling angle
            set(h_sp(i), 'XData', wx + rw*0.72*[cos(phi) -cos(phi)], ...
                         'YData', rw + rw*0.72*[sin(phi) -sin(phi)]);
        end

        % rod (tapered), bob, pivot
        w1 = 0.017; w2 = 0.011;
        set(h_rod, 'XData', [px+nv(1)*w1, bx2+nv(1)*w2, bx2-nv(1)*w2, px-nv(1)*w1], ...
                   'YData', [py+nv(2)*w1, by2+nv(2)*w2, by2-nv(2)*w2, py-nv(2)*w1]);
        [ux, uy] = circle(bx2, by2, rbob, 26);
        set(h_bob, 'XData', ux, 'YData', uy);
        set(h_hl,  'XData', bx2 - 0.32*rbob, 'YData', by2 + 0.32*rbob);
        set(h_piv, 'XData', px, 'YData', py);

        rc = c.rod;
        if ~isempty(Md) && Md(k) > 0.5, rc = c.catch; end
        set(h_rod, 'FaceColor', rc); set(h_bob, 'FaceColor', rc);

        % angle, measured from the upward vertical
        set(h_ref, 'XData', [px px], 'YData', [py py + L + 0.07]);
        aa = linspace(0, th, 24); ra = 0.22;
        set(h_arc, 'XData', px + ra*sin(aa), 'YData', py + ra*cos(aa));
        am = th/2;
        set(h_atxt, 'Position', [px + 1.55*ra*sin(am), py + 1.55*ra*cos(am), 0], ...
                    'String', sprintf('%.0f\\circ', rad2deg(mod(th+pi,2*pi)-pi)));

        % force arrow on the cart, red while saturated
        if has_u
            issat = abs(U(k)) >= 0.999*p.u_max;
            a = 0.9*cw*U(k)/p.u_max;
            [axv, ayv] = arrow(x, cy0 + ch/2, a, 0.026);
            set(h_frc, 'XData', axv, 'YData', ayv, 'FaceColor', pick(issat, c.sat, c.force));
            set(h_ftxt, 'Position', [x + 0.6*a, cy0 + ch/2 + 0.055, 0], ...
                        'String', pick(abs(a) > 0.03, 'F', ''), ...
                        'Color', pick(issat, c.sat, c.force));
        end

        % velocity arrow under the cart
        vs = 0.9*cw*v/max(p.v_max, eps);
        [axv, ayv] = arrow(x, -0.055, vs, 0.020);
        set(h_vel, 'XData', axv, 'YData', ayv);
        set(h_vtxt, 'Position', [x + 0.6*vs, -0.105, 0], ...
                    'String', pick(abs(vs) > 0.03, 'v', ''));

        % tip trail
        if opt.trace
            tipx = [tipx(2:end), bx2]; tipy = [tipy(2:end), by2];
            for i = 1:ntr
                set(h_tr(i), 'XData', tipx(i:i+1), 'YData', tipy(i:i+1));
            end
        end

        % readouts
        thw = mod(th + pi, 2*pi) - pi;
        lbl = { sprintf('t      %6.2f s', t(k)), ...
                sprintf('theta  %+6.1f deg', rad2deg(thw)), ...
                sprintf('x      %+6.3f m', x), ...
                sprintf('v      %+6.3f m/s', v) };
        if has_u
            lbl{end+1} = sprintf('u      %+6.2f N%s', U(k), ...
                pick(abs(U(k)) >= 0.999*p.u_max, '  SAT', ''));
        end
        set(h_txt, 'String', lbl);

        if ~isempty(Md)
            in_catch = Md(k) > 0.5;
            set(h_badge, 'FaceColor', pick(in_catch, c.catch, c.rod));
            set(h_btxt,  'String',    pick(in_catch, 'LQR CATCH', 'SWING-UP PUMP'));
        end

        % strips
        for i = 1:nstrip
            dd = sdata{i};
            set(h_done(i), 'XData', t(1:k), 'YData', dd(1:k));
            set(h_now(i),  'XData', t(k),   'YData', dd(k));
            set(h_cur(i),  'XData', [t(k) t(k)]);
        end

        drawnow;
        rest = wall_per_frame - toc;
        if rest > 0, pause(rest); end
    end

    if ishandle(fig)
        s = get(h_txt, 'String');
        if ~iscell(s), s = {s}; end
        s{end+1} = '-- finished --';
        set(h_txt, 'String', s);
        drawnow;
    end
end

% =====================================================================
function [xv, yv] = roundrect(x0, y0, w, h, r)
% Polygon outline of a rectangle with rounded corners.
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
% Horizontal arrow from (x0,y0) of signed length len, shaft half-width w/2.
    if abs(len) < 1e-6, xv = NaN; yv = NaN; return; end
    s  = sign(len);
    hl = min(abs(len), 0.055);            % head length
    sl = abs(len) - hl;                   % shaft length
    xv = x0 + s*[0, sl, sl, sl+hl, sl, sl, 0];
    yv = y0 +   [w/2, w/2, w, 0, -w, -w/2, -w/2];
end
