%% code friso – Longitudinal controller 



FindF16Dynamics;                      % trim + linear models (this clears first)
s = tf('s');
SS_long.OutputName

% --------------------Sec 4.1--------------------- (see logs for diagram)

%% 1. Plant: elevator -> q, n_z
sys_1     = SS_long({'q','ncg_z'}, 'Elevator_cmd')
sys_1_inv = -1 * sys_1


%% 2. Inner loop (q feedback)
% figure; rlocus(sys_1_inv(1,1)); sgrid(0.5, []); grid on
K_q = 17.0;   % deg / (rad/s)

sys_1_cl = feedback(sys_1_inv*K_q, 1, 1, 1)   % gyro and actuator = 1
damp(sys_1_cl);
% step(sys_1_cl(2,1), 10);   % quick check if it works

sys_1_cl.InputName = 'q_r';                   % makes it more readable
sys_1_outer = sys_1_cl('ncg_z','q_r')         % plant seen by the outer loop

%% 3. Outer loop gains (shared by both versions)
% K_p: (rad/s) per unit n_z, because the outer loop outputs q_r
% K_i: (rad/s) per (unit n_z · s)
z   = 3.3;      % ratio K_i/K_p. lecture used 3; tried 2, then 4, now 6
K_p = 0.07;   % first test 0.0745, then 0.12 (z=4), 0.09 for less overshoot
K_i = K_p*z;

PI = (s + z) / s;
sys_1_outer_ol = PI * sys_1_outer             % open loop, no gain yet

% root locus to choose the gain:
figure; rlocus(sys_1_outer_ol); sgrid(0.6, []); grid on

%% 4a. Outer loop – standard PI (P and I both on the error)
outer_cl = feedback(K_p * sys_1_outer_ol, 1); % accelerometer = 1 from diagram
damp(outer_cl);

% [y, t] = step(0.2*outer_cl, 0:0.01:10);
% y_4s = interp1(t, y, 4)
% info = stepinfo(0.2*outer_cl)

%% 4b. Outer loop – zero-less PI (Lec 11)
% PI in one go: overshoot and rise time were not cutting it, so Lec 11's
% zero-less form: K_p on the measured n_z only, integrator on the error.
G_damped = feedback(sys_1_outer, K_p);        % = G / (1 + K_p*G)
T_nz_zl  = feedback((K_i/s) * G_damped, 1);   % integrator in front, unit fb
damp(T_nz_zl)
stepinfo(0.2*T_nz_zl)
info = stepinfo(0.2*T_nz_zl);
info.RiseTime
info.Peak

[y, t] = step(0.2*T_nz_zl, 0:0.01:10);
y_4s = interp1(t, y, 4)
info = stepinfo(y, t, 0.2)

damp(sys_1_cl)

%% 5. Compare both
figure; step(0.2*outer_cl, 0.2*T_nz_zl, 10); grid on
legend('standard PI','zero-less PI')

figure; margin(K_p*sys_1_outer_ol)            % same loop for both versions

%% final:
figure; step(0.2*T_nz_zl, 10); grid on



%-----------------section 4.2-----------------------------
%% t_rise, peak and error values of the closed loop

t     = 0:0.001:10;
n_ref = 0.2 * (t < 5);
y     = lsim(T_nz_zl, n_ref, t);

figure; plot(t, n_ref, 'k--', t, y, 'b-'); grid on
xlabel('Time [s]'); ylabel('\Delta n_z [g]');
legend('Reference', 'Response');

i10  = find(y >= 0.02, 1);
i90  = find(y >= 0.18, 1);
t_rise = t(i90) - t(i10)

peak = max(y(t < 5))

err_final = max(abs(y(t >= 4 & t < 5) - 0.2))

%% elevator and airspeed during the pulse
q_r_sig = lsim(K_i/s, n_ref(:) - y, t) - K_p*y;              % outer controller output
de      = lsim(-feedback(K_q, sys_1_inv(1,1)), q_r_sig, t);  % elevator command [deg]
dV      = lsim(SS_long('Vt','Elevator_cmd'), de, t);          % airspeed change [ft/s]

de_peak = max(abs(de)) %makes sense, value is 0.2402 deg
dV_peak = max(abs(dV)) %makes sense, value is 12.5323 ft/s

%% -------------------sec4.3-----------------------------
SS_long.InputName

sys_2 = SS_long({'Vt','q','ncg_z'}, {'Thrust_cmd','Elevator_cmd'});

% Flip the sign of the elevator input only (same -1 as in 4.1), leave thrust as is
sys_2_inv = sys_2 * diag([1, -1]); %flips the elevator again, keep thrust normal, positive correlation
sys_2_inv.InputName = {'T', 'de'};
sys_2_inv.OutputName = {'V', 'q', 'nz'};
SS_long;

sys_2_inv;

%now close the n_z loop around the new sys_2_inv so we will use blocks,
%lines and a connect function to make it work together.

% Controller blocks same as from 4.1 but we need to add an input and output
% into the system so this works best.
Kq_block = tf(K_q);      Kq_block.InputName = 'e_q';  Kq_block.OutputName = 'de';
I_block  = K_i/s;        I_block.InputName  = 'e_n';  I_block.OutputName  = 'u_i';
Kp_block = tf(K_p);      Kp_block.InputName = 'nz';   Kp_block.OutputName = 'u_p';

% Summing junctions
sum_n = sumblk('e_n = n_ref - nz');
sum_q = sumblk('q_r = u_i - u_p');    %P only on the measured nz
sum_e = sumblk('e_q = q_r - q');

% Closed n_z loop, with thrust T as an extra outside input
sys_2_cl = connect(sys_2_inv, Kq_block, I_block, Kp_block, sum_n, sum_q, sum_e, ...
    {'n_ref','T'}, {'V','nz','de'});

% Plant seen by the airspeed controller: thrust -> airspeed, n_z loop closed
T_V = sys_2_cl('V','T');

step(sys_2_cl('nz','n_ref'), 'b-', T_nz_zl, 'r--', 10) %check if new connect way is still the same as the T_nz_zl from 4.1
%both lines should lay on top of eachother.


%see how uncontrolled system works:
step(T_V, 100)

%gain for change in thrust command: , derived in log
K_V = 52;

%close loop
T_V_closed  = feedback(K_V* T_V, 1);

%some data on the closed loop response:::
step(20*T_V_closed, 60)
t = 0:0.01:60;
y = step(20*T_V_closed, t);
error_T_V = 20 - y;
first_error_T_V = find(abs(error_T_V) < 12, 1);
first_error_T_V_in = t(first_error_T_V)
max_error_after30_T_V = max(abs(error_T_V(t >= 30)))
final_error_T_V = error_T_V(end)
%%
%phase margin check
margin(K_V*T_V)