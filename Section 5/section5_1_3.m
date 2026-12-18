%design parameters
Kr = 0.8;  Kb = 1;  omega_c = 1.25;
sr = -1; sb = 1;                       % signs of the gain blocks in the diagram
r2d = 180/pi;

% model
G = SS_lat({'phi','beta','p','r'}, {'Aileron_cmd','Rudder_cmd'});   % SS_lat generated in FindF16Dynamics
G.InputName  = {'da','dr'};
G.OutputName = {'phi','beta','p','r'};

% controller pieces
Wo  = tf([1 0],[1 omega_c]);  Wo.u = 'r';  Wo.y = 'rw';
er  = sumblk('e_r = r_ref - rw');
eb  = sumblk('e_b = b_ref - beta');
Gr  = ss(sr*Kr*r2d);  Gr.u = 'e_r';  Gr.y = 'dr_r';
Gb  = ss(sb*Kb*r2d);  Gb.u = 'e_b';  Gb.y = 'dr_b';
sdr = sumblk('dr = dr_r + dr_b');

CL = connect(G, Wo, er, eb, Gr, Gb, sdr, {'da','r_ref','b_ref'}, {'phi','beta','p','r'});

% open-loop modes (no influence from our controller)
damp(G);   
figure; pzmap(G); grid on; title('Open-loop lateral poles/zeros')

%root locus for yaw damper loop (I used this to set K_r = 0.8 - equivalent 
% to K_r = -0.8 in the simulink model
L_r = sr * r2d * Wo * G('r','dr'); %open-loop transfer function
figure; rlocus(L_r); title('Yaw damper root locus') %rlocus plots the roots of 1+L_r*K_r as K goes from 0 to infinity

%root locus for sideslip loop (first close the yaw rate loop, then use this
%to set K_b. 
sdr2 = sumblk('dr = dr_r + dr_b');
CLr  = connect(G, Wo, er, Gr, sdr2, {'da','dr_b','r_ref'}, {'phi','beta','p','r'});
L_b  = sb * r2d * CLr('beta','dr_b');
figure; rlocus(L_b); title('Sideslip root locus')

%pick washout filter frequency
for omega_c_test = [0.1 0.25 0.5 1 1.25 1.5 1.75 2]
    Wo = tf([1 0],[1 omega_c_test]);  Wo.u = 'r';  Wo.y = 'rw';
    CL = connect(G, Wo, er, eb, Gr, Gb, sdr, {'da','r_ref','b_ref'}, {'phi','beta','p','r'});
    fprintf('omega_c = %.2f\n', omega_c_test); damp(CL)
end

omega_c = 1.25
Wo = tf([1 0],[1 omega_c]); Wo.u = 'r';  Wo.y = 'rw';

%Final check of all poles with tuned values for Kr, Kb and omega_c
damp(CL)

