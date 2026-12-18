%design parameters (Kr, Kb and omega_c as set in previous section)
Kr = 0.8;  Kb = 1;  omega_c = 1.25; K_phi = 0.055
sr = -1; sb = 1; s_phi = -1  % signs of the gain blocks in the diagram
r2d = 180/pi;

% model
G = SS_lat({'phi','beta','p','r'}, {'Aileron_cmd','Rudder_cmd'});   % SS_lat generated in FindF16Dynamics
G.InputName  = {'da','dr'};
G.OutputName = {'phi','beta','p','r'};

% controller pieces
Wo  = tf([1 0],[1 omega_c]);  Wo.u = 'r';  Wo.y = 'rw';
er  = sumblk('e_r = r_ref - rw');
eb  = sumblk('e_b = b_ref - beta');
e_phi = sumblk('e_phi = phi_ref - phi')
Gr  = ss(sr*Kr*r2d);  Gr.u = 'e_r';  Gr.y = 'dr_r';
Gb  = ss(sb*Kb*r2d);  Gb.u = 'e_b';  Gb.y = 'dr_b';
G_phi = ss(s_phi*K_phi*r2d); G_phi.u = 'e_phi'; G_phi.y = 'da'
sdr = sumblk('dr = dr_r + dr_b');

CL = connect(G, Wo, er, eb, e_phi, Gr, Gb, G_phi, sdr, {'r_ref','b_ref', 'phi_ref'}, {'phi','beta','p','r'});

% open-loop modes (no influence from our controller)
damp(G);   
figure; pzmap(G); grid on; title('Open-loop lateral poles/zeros')

%root locus for yaw damper loop (I used this to set K_r = 0.8 - equivalent 
% to K_r = -0.8 in the simulink model
L_r = sr * r2d * Wo * G('r','dr'); %open-loop transfer function
figure; rlocus(L_r); title('Yaw damper root locus'); sgrid(0.5,[]); xlim([-12 2]); ylim([-8 8]); %rlocus plots the roots of 1+L_r*K_r as K goes from 0 to infinity

%root locus for sideslip loop (first close the yaw rate loop, then use this
%to set K_b. 
sdr2 = sumblk('dr = dr_r + dr_b');
CLr  = connect(G, Wo, er, Gr, sdr2, {'dr_b','r_ref'}, {'phi','beta','p','r'});
L_b  = sb * r2d * CLr('beta','dr_b');
figure; rlocus(L_b); title('Sideslip root locus'); sgrid(0.5,[]); xlim([-12 2]); ylim([-8 8]);

%pick washout filter frequency
for omega_c = [0.1 0.25 0.5 1 1.25 1.5 1.75 2]
    Wo = tf([1 0],[1 omega_c]);  Wo.u = 'r';  Wo.y = 'rw';
    CL = connect(G, Wo, er, eb, Gr, Gb, sdr, {'r_ref','b_ref'}, {'phi','beta','p','r'});
    fprintf('omega_c = %.2f\n', omega_c); damp(CL)
end

omega_c = 1.25
Wo = tf([1 0],[1 omega_c]); Wo.u = 'r';  Wo.y = 'rw';

%root locus for phi loop (loops for r and beta closed)
CL_phi = connect(G, Wo, Gr, Gb, er, eb, sdr, {'da','r_ref','b_ref'}, {'phi','beta','p','r'})
L_phi = s_phi * r2d * CL_phi('phi', 'da')
figure; rlocus(L_phi); title('Roll angle root locus'); sgrid(0.5,[]); xlim([-12 2]); ylim([-8 8]);


%% D1: +5 deg initial roll angle, phi_ref = 0, heading loop off, noise off
CL_full = connect(G, Wo, er, eb, e_phi, Gr, Gb, G_phi, sdr, ...
    {'phi_ref','r_ref','b_ref'}, {'phi','beta','p','r','da','dr'});

% initial state: put 5 deg in the roll-angle state only
phi0 = deg2rad(5);
x0 = zeros(order(CL_full),1);
ip = find(strcmpi(CL_full.StateName,'phi'));     % check CL_full.StateName for your name
if ~isempty(ip)
    x0(ip) = phi0;
else
    % fallback: use the phi row of C (works if phi is a pure state)
    c = CL_full.C(1,:);
    x0 = c' * phi0 / (c*c');
end

t = (0:0.01:15)';
[y,t] = initial(CL_full, x0, t);

phi_deg = rad2deg(y(:,1));
da_deg  = y(:,5);          % aileron command perturbation [deg]
dr_deg  = y(:,6);          % rudder command perturbation [deg]

% 1) |phi| <= 1 deg from some time on, and stays there
outside = abs(phi_deg) > 1;
t_in = t(find(outside,1,'last')+1);      % time after which it never leaves the band
fprintf('Enters and stays in +-1 deg band at t = %.2f s (need <= 3 s)\n', t_in);

% 2) surface rates [deg/s]
da_rate = diff(da_deg)./diff(t);
dr_rate = diff(dr_deg)./diff(t);
fprintf('Peak aileron: %.2f deg (perturbation), peak rate %.1f deg/s (limit 80)\n', ...
    max(abs(da_deg)), max(abs(da_rate)));
fprintf('Peak rudder : %.2f deg (perturbation), peak rate %.1f deg/s (limit 120)\n', ...
    max(abs(dr_deg)), max(abs(dr_rate)));

% 3) closed-loop damping and stability
damp(CL_full)

figure;
subplot(2,1,1); plot(t,phi_deg); hold on; yline(1,'r--'); yline(-1,'r--'); xline(3,'k:');
ylabel('\phi [deg]'); grid on; title('D1: +5° initial roll angle')
subplot(2,1,2); plot(t,da_deg,t,dr_deg); legend('\delta_a','\delta_r'); 
xlabel('t [s]'); ylabel('deflection [deg]'); grid on