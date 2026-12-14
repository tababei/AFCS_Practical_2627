% code Alex - Longitudinal Controller 
% Altitude Controller
% ----------sec 4.4----------

setup_f16;
Long_friso_structured;

%% 1. Altitude outer loop commanding nz
SS_long.OutputName
SS_long.InputName

%Controller blocks from sec 4.1, 4.2, 4.3
Kq_block
I_block
Kp_block

%Airspeed controller gain
K_V

sys_3 = SS_long({'Vt','q','ncg_z','h'}, {'Thrust_cmd','Elevator_cmd'});     %adding h as additional output
sys_3_inv = sys_3 * diag([1, -1]);      %flipping elevator sign, keep thrust normal
sys_3_inv.InputName = {'T','de'};
sys_3_inv.OutputName = {'V','q','nz','h'};

%Airspeed proportional controller
KV_block = tf(K_V);        KV_block.InputName = 'e_V';   KV_block.OutputName = 'T';

%Summing Airspeed junction
sum_V = sumblk('e_V = V_ref - V');

%% 2. Effective transfer function from n_ref -> h

%% 3. Controller selection and tuning from lec 11

%% 4. Closed loop system

%% 5. L3 and L4 verification using initial conditions

%% 6. Check elevator and trust positions and rates within limits



