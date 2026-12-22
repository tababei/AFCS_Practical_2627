% code Alex - Longitudinal Controller 
% Altitude Controller
% ----------sec 4.4----------

setup_f16;
Long_friso_structured;

%% 1. Altitude outer loop commanding nz
sys_3 = SS_long({'Vt','q','ncg_z','h'}, {'Thrust_cmd','Elevator_cmd'});     %adding h as additional output
sys_3_inv = sys_3 * diag([1, -1]);      %flipping elevator sign, keep thrust normal
sys_3_inv.InputName = {'T','de'};
sys_3_inv.OutputName = {'V','q','nz','h'};

%Airspeed proportional controller
KV_block = tf(K_V);        KV_block.InputName = 'e_V';   KV_block.OutputName = 'T';

%Airspeed error summing junction
sum_V = sumblk('e_V = V_ref - V');

%Close the normalload and airspeed feedback loops
opts = connectOptions('simplify', false);
sys_3_cl = connect(sys_3_inv, Kq_block, I_block, Kp_block, KV_block, sum_n, sum_q, sum_e, sum_V, {'n_ref','V_ref'}, {'h','V','nz','de','T'}, opts);

%% 2. Effective transfer function from n_ref -> h
%Plant seen by the altitude controller: normal load -> altitude
T_h = sys_3_cl('h','n_ref');

%printing effective transfer functions with poles and zeros with inner systems engaged
tf(T_h) 
pole(T_h)
zero(T_h)

%% 3. Controller selection and tuning from lec 11
%Root locus of uncompensated altitude plant
figure; rlocus(T_h); grid on; title('Root locus of effective altitude plant');

%Define possible compensator pole and zero (must both be positive and p_h > z_h)
z_h = 0.12;
p_h = 2;

%Define altitude controller gain
K_h = 0.024;

%Define lead compensator w/o gain
Lead = (s+z_h)/(s+p_h);

%Define compensated ol system
sys_3_outer_ol = Lead * T_h;

%Root locus of compensated altitude plant
figure; rlocus(sys_3_outer_ol); grid on; title('Root locus of compensated altitude plant');
xlim([-3 1]);
ylim([-3 3]);

%% 4. Closed loop system
%Closed loop pole locations and damping
outer_h_cl = feedback(K_h *sys_3_outer_ol, 1);
disp('---------------4.4 Closed loop outer------------------')
pole(outer_h_cl)
damp(outer_h_cl)
isstable(outer_h_cl)

%Freq response and bandwidth 
figure; margin(K_h*sys_3_outer_ol); grid on;

%altitude controller block
Lead_block = ss(-p_h, p_h, K_h*(z_h/p_h-1), K_h);
Lead_block.StateName = {'e_h_f'};    %represents filtered altitude error
Lead_block.InputName = 'e_h';
Lead_block.OutputName = 'n_ref';

%Altitude error summing junction
sum_h = sumblk('e_h = h_ref - h');

%Close the altitude feedback loop
sys_4_cl = connect(sys_3_cl, Lead_block, sum_h, {'h_ref','V_ref'}, {'h','V','nz','n_ref','de','T'}, opts);

%Check complete longitudinal closed loop system
disp('---------------4.4 Complete closed loop------------------')
sys_4_cl.StateName
pole(sys_4_cl)
damp(sys_4_cl)
isstable(sys_4_cl)

%% 5. L3 and L4 verification using initial conditions
t = (0:0.01:60)';    %column vec
x0 = zeros(size(sys_4_cl.A,1),1);      %column vec of zeros with an entry for each row of sys_4_cl

%finding error states of altitude and filtered altitude 
idx_h = find(strcmp(sys_4_cl.StateName, 'h'));
idx_ehf = find(strcmp(sys_4_cl.StateName, 'e_h_f'));

%initial altitude disturbance
x0(idx_h) = 100;

%initial filtered alritude error
x0(idx_ehf) = -100;

%altitude and airspeed reference perturbations
u = zeros(length(t),2);

%simulate initial altitude disturbance
[y,t,x] = lsim(sys_4_cl,u,t,x0);

%altitude and airspeed including trim
h = 10000 + y(:,1);
V = 600 + y(:,2);

%actual and commanded normal load changes
nz = y(:,3);
nz_ref = y(:,4);

%L3 altitude within +-30 ft withis 30s
error_h = 10000 - h;
max_error_h_after30 = max(abs(error_h(t>=30))); %finding max error after period
L3_succesful = max_error_h_after30 <= 30;       %comparing it to the limit
%

%L4 max absolut normal load increment 
nz_peak = max(abs(nz));
L4_succesful = nz_peak <= 0.5;

%plotting the plots
%L3 - Altitude response
figure; plot(t,h); grid on
yline(10000,'--');
yline(9970,'r:');
yline(10030,'r:');
xlabel('Time (seconds)');
ylabel('Amplitude (ft)');
title('Initial Condition Response');
subtitle('From: \Delta h(0) = +100 ft To: h');
ax = gca;
ax.YAxis.Exponent = 0;

%L4 - Normal-load response
figure; plot(t,nz_ref,t,nz); grid on
yline(0.5,'r:','HandleVisibility','off');
yline(-0.5,'r:','HandleVisibility','off');
xlabel('Time (seconds)');
ylabel('Amplitude');
title('Initial Condition Response');
subtitle('From: \Delta h(0) = +100 ft To: \Delta n_z');
legend('Reference','Response')

%% 6. Check elevator and thrust positions and rates within limits



