%% RUN_ALL_TRIALS  Run every trial in order.
%
% Each trial is self-contained and can be run on its own. Trials 5-8 load
% design gains saved by trial 4 (and trial 6 loads trial 5's observer), so
% running them in order from a clean folder is the safe way.
%
% Written as a straight-line sequence rather than a loop on purpose: every
% trial begins with `clear`, which wipes the caller's workspace too, so a loop
% counter would not survive the first iteration.
%
% Total run time: about five minutes.

setup_project();

fprintf('\n########## 1/9  Model and linearization ##########\n\n');
run('trial1_model_and_linearization.m');  close all;

fprintf('\n########## 2/9  Open-loop analysis ##########\n\n');
run('trial2_openloop_analysis.m');        close all;

fprintf('\n########## 3/9  Pole placement ##########\n\n');
run('trial3_pole_placement.m');           close all;

fprintf('\n########## 4/9  LQR ##########\n\n');
run('trial4_lqr_design.m');               close all;

fprintf('\n########## 5/9  Luenberger observer ##########\n\n');
run('trial5_observer_design.m');          close all;

fprintf('\n########## 6/9  LQG and loop transfer recovery ##########\n\n');
run('trial6_lqg_kalman.m');               close all;

fprintf('\n########## 7/9  Reference tracking ##########\n\n');
run('trial7_tracking_integral.m');        close all;

fprintf('\n########## 8/9  Nonlinear validation ##########\n\n');
run('trial8_nonlinear_validation.m');     close all;

fprintf('\n########## 9/9  Swing-up under the cart-speed limit ##########\n\n');
run('trial9_swingup.m');              close all;

fprintf('\n\nAll trials finished.\n');
