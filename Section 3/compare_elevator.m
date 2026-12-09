FindF16Dynamics;                      % trim + linear models (this clears first)

% ----------------- SECTION 3.5 ------------------------

%Linearized system
SS_long.InputName
G_el = SS_long(:, 'Elevator_cmd')
a = 1; % elevator step size [deg]

%step(a*G_el, 20)

[y,t] = step(a*G_el, 0:0.01:20);        % y: one column per output

% Trim values for each output, in the order of SS_long.OutputName
SS_long.OutputName                      % check the order first
y0 = [trim.state(3)  trim.state(5)  trim.state(7)  trim.state(8)  trim.state(11)  1];

y_abs = y+y0;                         % implicit expansion adds y0 to each row

names = SS_long.OutputName;
figure
tiledlayout(numel(names),1)
for k = 1:numel(names)
    nexttile
    plot(t, y_abs(:,k)); grid on
    ylabel(names{k})
end
xlabel('Time (s)')


%Non-linear system

out = sim('Controller_template_sec3','StopTime','20');

% If sim_outputs is not in the base workspace, take it from out:
if ~exist('sim_outputs','var'), sim_outputs = out.sim_outputs; end

t = sim_outputs.Time;
d = sim_outputs.Data;

% Linear response (deviation from trim)
tl = (0:0.01:20)';
u = zeros(numel(tl),2);               % columns follow SS_long.InputName
u(:,2) = a*(tl >= 1);                 % check that column 2 is the elevator
yl = lsim(SS_long,u,tl);

% Nonlinear deviation from trim
h_nl  = d(:,3)  - d(1,3);
V_nl  = d(:,7)  - d(1,7);
nz_nl = d(:,15) - d(1,15);

figure
tiledlayout(6,1)
nexttile; plot(t, d(:,3));  grid on; ylabel('h (ft)')
nexttile; plot(t, d(:,5));  grid on; ylabel('theta (deg)')
nexttile; plot(t, d(:,7));  grid on; ylabel('Vt (ft/s)')
nexttile; plot(t, d(:,8));  grid on; ylabel('alpha (deg)')
nexttile; plot(t, d(:,11));  grid on; ylabel('q (ft/s)')
nexttile; plot(t, d(:,15)); grid on; ylabel('n_{cg,z}')
xlabel('Time (s)')