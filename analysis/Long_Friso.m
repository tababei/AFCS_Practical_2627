%code friso Longitudinal controller

FindF16Dynamics;                      % trim + linear models (this clears first)

%--------------sec 4.1 see logs for diagram-------------------

sys_1 = SS_long({'q', 'ncg_z' }, 'Elevator_cmd')

%damp(sys_1)

sys_1_inv = -1 * sys_1

%figure; 
%rlocus(sys_1_inv(1,1)); 
%sgrid(0.5, []); 
%grid on


K_q = 3.8;   % deg / (rad/s)

%-----closing innerloop----------

sys_1_cl = feedback(sys_1_inv*K_q, 1, 1, 1) %gyro and actuator = 1

damp(sys_1_cl);

% step(sys_1_cl(2,1), 10);  %quick check if it works

%----- now the outer loop-------

sys_1_cl.InputName = 'q_r'; %makes it more readable

sys_1_outer = sys_1_cl('ncg_z','q_r')

s = tf('s');
z = 6; %value from lecture was 3 so good try, ratio of K_i / K_p, first z was 2 second is 4
PI = (s + z) / s;

%K_p = 0.12;  z = 4;  K_i = K_p*z;

K_p = 0.12; %first test is 0.0745 second is 0.12 with higher Z =4, now 0.09 for less overshoot.

%i put the integral and the proportional controller in 1 go in there but
%the overshoot and risetime were just not cutting it so lec 11 gave a way
%to make it zeroless which would help with this problem so thats this:


% K_p on the measured n_z only (feedback path)
G_damped = feedback(sys_1_outer, K_p);      % = G / (1 + K_p*G)

% integrator in front, close with unit feedback
T_nz_zl = feedback((K_i/s) * G_damped, 1);

% open loop no gain to check with rlocus which gain to use:
%figure; rlocus(sys_1_outer_ol); sgrid(0.7, []); grid on


sys_1_outer_ol = PI * sys_1_outer    %no gain yet

% check: same poles as the old PI loop?
T_nz_PI = feedback(K_p*sys_1_outer_ol, 1);
outer_cl = feedback(K_p * sys_1_outer_ol, 1);   % accelerometer = 1 from diagram
damp(outer_cl);  damp(T_nz_zl);

figure; step(0.2*outer_cl, 0.2*T_nz_zl, 10); grid on
legend('standard PI','zero-less PI')
stepinfo(0.2*T_nz_zl)




%figure; step(0.2*outer_cl, 10); grid on
%info = stepinfo(0.2*outer_cl) 

%[y, t] = step(0.2*outer_cl, 0:0.01:10);
%y_4s = interp1(t, y, 4)

SS_long.OutputName;

%%
figure; margin(K_p*sys_1_outer_ol)
figure; margin(K_p*T_nz_zl)


%K_p: (rad/s) per unit n_z, because the outer loop outputs q_r
%K_i: (rad/s) per (unit n_z · s)

damp(T_nz_zl)

rlocus(sys_1_outer_ol)
sgrid(0.6, [])