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
sys_3_cl = connect(sys_3_inv, Kq_block, I_block, Kp_block, KV_block, sum_n, sum_q, sum_e, sum_V, {'n_ref','V_ref'}, {'h','V','nz','de','T'} );

%% 2. Effective transfer function from n_ref -> h
%Plant seen by the altitude controller: normal load -> altitude
T_h = sys_3_cl('h','n_ref');

%printing effective transfer functions with inner systems engaged
tf(T_h) 

%% 3. Controller selection and tuning from lec 11
%Root locus of uncompensated altitude plant
figure; rlocus(T_h); grid on; title('Root locus of effective altitude plant');

%Define possible compensator pole and zero (must both be positive and p_h > z_h)
z_h = 1;
p_h = 2;

%Define lead compensator w/o gain
Lead = (s+z_h)/(s+p_h);

%Define compensated ol system
sys_3_outer_ol = Lead * T_h;

%Root locus of compensated altitude plant
figure; rlocus(sys_3_outer_ol); grid on; title('Root locus of compensated altitude plant');

%Controller gain selection
[K_h, poles] = rlocfind(sys_3_outer_ol);

%Closed loop pole locations and damping
outer_h_cl = feedback(K_h *sys_3_outer_ol, 1);
damp(outer_h_cl)

%Freq response and bandwidth 
figure; margin(K_h*sys_3_outer_ol); grid on;


%% 4. Closed loop system

%% 5. L3 and L4 verification using initial conditions

%% 6. Check elevator and thrust positions and rates within limits



