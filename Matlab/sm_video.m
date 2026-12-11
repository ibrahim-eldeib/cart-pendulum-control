function sm_video(mdl, file, done, timeout)
% SM_VIDEO  Record the last run of a Simscape model from the Mechanics
% Explorer to an MP4, then call done() once the file is complete.
%
%   sm_video(mdl, file)              mdl has just been simulated with the
%                                    Mechanics Explorer open
%   sm_video(mdl, file, done)        done: function handle, called when the
%                                    MP4 can be read (e.g. the next video)
%   sm_video(mdl, file, done, timeout)   give up after timeout s (180)
%
%   WHY THE CALLBACK. smwritevideo only queues the recording: the
%   Mechanics Explorer renders and encodes the frames while MATLAB is IDLE
%   at the prompt, not while a script or function is still running (pause
%   or drawnow do not let it proceed). Waiting in a loop therefore waits
%   forever, and closing the model or MATLAB right after smwritevideo leaves
%   an MP4 with no index that no player opens. So this returns at once and a
%   timer watches the file; keep the model open until done() runs.
%   Markers added by sm_view_box are removed, and the mechanism turned
%   back, once the video is written.
%   Needs the MATLAB desktop: under matlab -batch the Mechanics Explorer
%   never opens and nothing is written.

    if nargin < 3, done = []; end
    if nargin < 4 || isempty(timeout), timeout = 180; end
    [d, n] = fileparts(file);
    file = fullfile(d, [n '.mp4']);
    if exist(file, 'file'), delete(file); end
    smwritevideo(mdl, fullfile(d, n), 'PlaybackSpeedRatio', 1, 'FrameRate', 30, ...
        'VideoFormat', 'mpeg-4');

    t0 = tic;
    tm = timer('ExecutionMode', 'fixedSpacing', 'Period', 1, 'TimerFcn', @poll);
    start(tm);

    function poll(~, ~)
        ok = readable(file);
        if ~ok && toc(t0) < timeout, return; end
        stop(tm); delete(tm);
        remove_view_box(mdl);
        if ok
            f = dir(file);
            fprintf('Video written: %s (%.0f kB)\n', file, f.bytes/1024);
        else
            warning('sm_video: %s not complete after %g s', file, timeout);
        end
        if ~isempty(done), done(); end
    end
end

function remove_view_box(mdl)
% Undo sm_view_box, if it ran: take out the markers and restore the rail
% mount's rotation (the model is not saved).
    if ~bdIsLoaded(mdl), return; end
    rt = find_system(mdl, 'LookUnderMasks', 'all', 'Type', 'Block');
    for i = 1:numel(rt)
        old = get_param(rt{i}, 'UserData');
        if isstruct(old) && isfield(old, 'RotationArbitraryAxis')
            for f = fieldnames(old)', set_param(rt{i}, f{1}, old.(f{1})); end
            set_param(rt{i}, 'UserData', []);
        end
    end
    b = find_system(mdl, 'LookUnderMasks', 'all', 'Regexp', 'on', 'Name', '^ViewBox ');
    for i = 1:numel(b)
        ph = get_param(b{i}, 'PortHandles');
        for h = [ph.LConn ph.RConn]
            l = get_param(h, 'Line');
            if l > 0, delete_line(l); end
        end
    end
    for i = 1:numel(b), delete_block(b{i}); end
end

function ok = readable(file)
    ok = false;
    f = dir(file);
    if isempty(f) || f.bytes == 0, return; end
    try
        v = VideoReader(file); ok = v.NumFrames > 0;
    catch
    end
end
