function dpend_animate(r, p, varargin)
% DPEND_ANIMATE  Play a double-pendulum run on screen, optionally to video.
%
%   dpend_animate(r, p)
%   dpend_animate(r, p, 'name', value, ...)
%
%   r  a run from dpend_sim or dpend_simscape('run', ...): r.t, r.Z =
%      [x th1 th2 xd th1d th2d], and optionally r.U (force)
%   p  plant struct from dpend_params (limits, link lengths)
%
%   Options
%     'title'   text above the animation                       ('')
%     'speed'   playback rate, 1 = real time                    (1)
%     'fps'     frames per second                               (30)
%     'video'   file name: also write an MPEG-4 video           ('')
%     'gif'     file name: also write an animated GIF           ('')
%
%   Same look as pend_animate: the machine to scale, cart on its rail with
%   red end stops at +-x_max, the force as an orange arrow (full length =
%   u_max, red while saturated), and below it two strips -- both link
%   angles, and the force -- drawn as the run plays.

    opt = struct('title', '', 'speed', 1, 'fps', 30, 'video', '', 'gif', '');
    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        if ~isfield(opt, key), error('dpend_animate: unknown option "%s"', varargin{i}); end
        opt.(key) = varargin{i+1};
    end
    t = r.t(:); Z = r.Z; U = zeros(size(t)); if isfield(r, 'U'), U = r.U(:); end
    dt = t(2) - t(1);
    stride = max(1, round(opt.speed/(opt.fps*dt)));
    frames = 1:stride:numel(t);

    ink = [0.12 0.16 0.23]; grey = [0.58 0.62 0.70]; faint = [0.88 0.90 0.93];
    navy = [0.11 0.23 0.37]; teal = [0.05 0.55 0.55]; orange = [0.92 0.45 0.10];
    red = [0.80 0.15 0.15]; cartc = [0.77 0.21 0.21];

    L1 = p.L1; L2 = p.L2_draw; H = L1 + L2;
    fig = figure('Color', 'w', 'Position', [100 100 960 640], 'Name', 'Double pendulum');
    ax = axes(fig, 'Position', [0.06 0.36 0.88 0.56]); hold(ax, 'on'); axis(ax, 'equal');
    xl = [-p.x_max - 0.12, p.x_max + 0.12];
    xlim(ax, xl); ylim(ax, [-0.12, H + 0.08]); axis(ax, 'off');
    title(ax, opt.title, 'Color', ink, 'FontWeight', 'normal');

    plot(ax, xl, [0 0], '-', 'Color', grey, 'LineWidth', 1.2);
    for s = [-1 1]
        patch(ax, s*(p.x_max + [0 0.03 0.03 0]), [-0.03 -0.03 0.03 0.03], red, 'EdgeColor', 'none');
    end
    cw = 0.08; ch = 0.04;
    h_cart = patch(ax, NaN(1,4), NaN(1,4), cartc, 'EdgeColor', ink*0.6);
    h_l1 = plot(ax, NaN, NaN, '-', 'Color', navy, 'LineWidth', 6);
    h_l2 = plot(ax, NaN, NaN, '-', 'Color', teal, 'LineWidth', 6);
    h_j  = plot(ax, NaN, NaN, 'o', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', ink, 'MarkerSize', 7);
    h_up = plot(ax, NaN, NaN, ':', 'Color', grey, 'LineWidth', 1);
    h_F  = plot(ax, NaN, NaN, '-', 'Color', orange, 'LineWidth', 3);
    h_tx = text(ax, xl(1) + 0.02, H + 0.04, '', 'Color', ink, 'FontName', 'FixedWidth');

    s1 = axes(fig, 'Position', [0.08 0.20 0.86 0.12]); hold(s1, 'on'); grid(s1, 'on');
    th = rad2deg(mod(Z(:,2:3) + pi, 2*pi) - pi);
    plot(s1, t, th, '-', 'Color', faint, 'LineWidth', 1.2);
    h_a1 = plot(s1, NaN, NaN, '-', 'Color', navy, 'LineWidth', 1.6);
    h_a2 = plot(s1, NaN, NaN, '-', 'Color', teal, 'LineWidth', 1.6);
    ylabel(s1, '\theta_1, \theta_2 (deg)'); xlim(s1, t([1 end]));
    s2 = axes(fig, 'Position', [0.08 0.05 0.86 0.12]); hold(s2, 'on'); grid(s2, 'on');
    plot(s2, t, U, '-', 'Color', faint, 'LineWidth', 1.2);
    plot(s2, t([1 end]), p.u_max*[1 1], '--', 'Color', red); plot(s2, t([1 end]), -p.u_max*[1 1], '--', 'Color', red);
    h_u = plot(s2, NaN, NaN, '-', 'Color', orange, 'LineWidth', 1.6);
    ylabel(s2, 'F (N)'); xlabel(s2, 'time (s)'); xlim(s2, t([1 end]));
    ylim(s2, 1.15*p.u_max*[-1 1]);

    vw = [];
    if ~isempty(opt.video)
        vw = VideoWriter(opt.video, 'MPEG-4'); vw.FrameRate = opt.fps; vw.Quality = 95; open(vw);
    end
    for k = frames
        x = Z(k,1); a1 = Z(k,2); a2 = Z(k,3);
        P1 = [x, 0]; P2 = P1 + L1*[sin(a1) cos(a1)]; P3 = P2 + L2*[sin(a2) cos(a2)];
        set(h_cart, 'XData', x + cw/2*[-1 1 1 -1], 'YData', ch/2*[-1 -1 1 1]);
        set(h_l1, 'XData', [P1(1) P2(1)], 'YData', [P1(2) P2(2)]);
        set(h_l2, 'XData', [P2(1) P3(1)], 'YData', [P2(2) P3(2)]);
        set(h_j,  'XData', [P1(1) P2(1)], 'YData', [P1(2) P2(2)]);
        set(h_up, 'XData', [x x], 'YData', [0 H]);
        fl = 0.25*U(k)/p.u_max;
        set(h_F, 'XData', x + sign(fl)*cw/2 + [0 fl], 'YData', [0 0], ...
            'Color', iff(abs(U(k)) >= 0.999*p.u_max, red, orange));
        set(h_tx, 'String', sprintf('t = %5.2f s   x = %+.3f m   th1 = %+5.1f   th2 = %+5.1f deg   F = %+.2f N', ...
            t(k), x, th(k,1), th(k,2), U(k)));
        set(h_a1, 'XData', t(1:k), 'YData', th(1:k,1));
        set(h_a2, 'XData', t(1:k), 'YData', th(1:k,2));
        set(h_u,  'XData', t(1:k), 'YData', U(1:k));
        drawnow;
        if ~isempty(vw), writeVideo(vw, getframe(fig)); end
        if ~isempty(opt.gif)
            [im, map] = rgb2ind(frame2im(getframe(fig)), 128);
            if k == frames(1)
                imwrite(im, map, opt.gif, 'gif', 'LoopCount', Inf, 'DelayTime', 1/opt.fps);
            else
                imwrite(im, map, opt.gif, 'gif', 'WriteMode', 'append', 'DelayTime', 1/opt.fps);
            end
        end
        if isempty(vw) && isempty(opt.gif), pause(stride*dt/opt.speed); end
    end
    if ~isempty(vw), close(vw); end
end

function out = iff(c, a, b)
    if c, out = a; else, out = b; end
end
