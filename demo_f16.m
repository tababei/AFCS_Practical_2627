%DEMO_F16 Run the nonlinear plant in MATLAB, without Simulink.
setup_f16;

% Edit these settings. Fidelity: 0 = low, 1 = high.
velocity = 600;          % ft/s
altitude = 10000;        % ft
fidelity = 0;
stopTime = 5;            % s
showPlots = true;
showReplay = false;     % Optional MATLAB graphics; no 3D toolbox required.

trim = f16_trim(velocity,altitude,fidelity,'level');
disp(table(trim.residualNames',trim.residual,trim.tolerance,...
    'VariableNames',{'Residual','Value','Tolerance'}));
[t,x] = f16_simulate(trim,linspace(0,stopTime,501));
% t is in seconds; x contains the 12 absolute plant states (ft and rad).
% This example holds the controls and LEF at their trim values.
if showPlots
    figure('Name','F-16 MATLAB simulation');
    tiledlayout(3,1);
    nexttile; plot(t,x(:,3)); grid on;
    ylabel('Altitude (ft)');
    nexttile; plot(t,x(:,7)); grid on;
    ylabel('Airspeed (ft/s)');
    nexttile; plot(t,x(:,1)); grid on;
    ylabel('North position (ft)'); xlabel('Time (s)');
end
if showReplay, f16_replay(t,x); end


fprintf('Trim accepted: %d\n', trim.accepted)


