%design parameters
Kr = 3;  Kb = 1;  omega_c = 1;
sr = -1; sb = -1;                       % signs of the gain blocks in the diagram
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

%root locus for yaw damper loop
L_r = sr * r2d * Wo * G('r','dr'); %open-loop transfer function
figure; rlocus(L_r); sgrid; title('Yaw damper root locus')