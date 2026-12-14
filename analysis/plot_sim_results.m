%% Example code to plot simulation results

% Plot control inputs
figure
plot(sim_inputs_sec5.Time, sim_inputs_sec5.Data, 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('Control input')
legend('thurst', 'aileron', 'elevator', 'rudder', 'Location', 'best')


%% Plot Euler angles states without noise
figure
plot(sim_outputs_sec5.Time, sim_outputs_sec5.Data(:,4:6), 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('Euler angle (rad)')
legend('Roll', 'Pitch', 'Yaw', 'Location', 'best')

%% Plot Euler angle rates without noise
figure
plot(sim_outputs_sec5.Time, sim_outputs_sec5.Data(:,4:6), 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('Euler angle (rad)')
legend('Roll', 'Pitch', 'Yaw', 'Location', 'best')

%% Plot normal load with noise
figure
plot(sim_noisy_outputs_sec5.Time, sim_noisy_outputs_sec5.Data(:,12), 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('normal load (g)')
legend('normal load', 'Location', 'best')