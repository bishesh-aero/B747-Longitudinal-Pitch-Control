%% PID Pitch Attitude Controller Design & Verification (2-DOF: No Derivative Kick)
clear; clc; close all;

% 1. Load aircraft parameters and state-space matrices
init_b747;

% 2. Build SISO pitch plant: delta_e (rad) -> theta (rad)
sys_siso = ss(A, B, C_siso, D_siso);
G_pitch  = tf(sys_siso);

% Invert sign because M_delta_e < 0 (negative delta_e pitches nose up)
G_plant = -G_pitch;

% 3. Tuned 2-DOF PIDF Gains (Derivative acts on feedback theta only, c = 0)
% 3. Tuned 2-DOF PIDF Gains (b = 0.65 proportional weight, c = 0 no derivative kick)
Kp = 3.2;
Ki = 1.6;
Kd = 2.6;
Tf = 0.05;
N  = 1 / Tf;   % Filter coefficient N = 20 for Simulink PID block
b  = 0.65;     % Proportional setpoint weight (reduces overshoot)
c  = 0;        % Derivative setpoint weight (prevents elevator spike)

s = tf('s');
C_ff = b*Kp + Ki/s;                      % Forward path (acts on theta_ref)
C_fb = Kp + Ki/s + (Kd*s)/(Tf*s + 1);    % Feedback path (acts on measured theta)
fprintf('================ PID CONTROLLER GAINS ================\n');
fprintf('Kp = %.4f | Ki = %.4f | Kd = %.4f | Tf = %.4f s (N = %.1f)\n', Kp, Ki, Kd, Tf, N);

% 4. Closed-loop transfer functions (minreal cancels redundant pole-zero pairs)
T_cl = minreal(C_ff * feedback(G_plant, C_fb));      % theta_ref -> theta
U_cl = minreal(C_ff * feedback(1, C_fb * G_plant));  % theta_ref -> u_pid

% 5. Simulate +5 deg pitch-up step command over 15 seconds
theta_ref_deg = 5;
theta_ref_rad = deg2rad(theta_ref_deg);
t = 0:0.01:15;

[y_rad, ~] = step(T_cl * theta_ref_rad, t);
[u_rad, ~] = step(U_cl * theta_ref_rad, t);

theta_deg   = rad2deg(y_rad);
delta_e_deg = -rad2deg(u_rad);         % Actual elevator deflection (deg)

% 6. Evaluate time-domain performance against design targets
info    = stepinfo(T_cl);
ess_pct = abs(theta_ref_deg - theta_deg(end)) / theta_ref_deg * 100;
de_peak = max(abs(delta_e_deg));

fprintf('\n=========== CLOSED-LOOP PERFORMANCE (5 deg Step) ===========\n');
fprintf('Rise Time (Tr)        : %.3f s   (Target: < 2.0 s)\n', info.RiseTime);
fprintf('Overshoot (Mp)        : %.2f %%   (Target: < 10.0 %%)\n', info.Overshoot);
fprintf('Settling Time (Ts)    : %.3f s   (Target: < 5.0 - 10.0 s)\n', info.SettlingTime);
fprintf('Steady-State Error    : %.3f %%   (Target: < 2.0 %%)\n', ess_pct);
fprintf('Peak Elevator |de|    : %.2f deg (Limit : <= 20.0 deg)\n', de_peak);
fprintf('============================================================\n\n');

% 7. Plot closed-loop pitch tracking & elevator deflection
figure('Name', 'Closed-Loop PID Pitch Step Response', 'NumberTitle', 'off');

subplot(2,1,1);
plot(t, theta_deg, 'b', 'LineWidth', 1.8); hold on;
yline(theta_ref_deg, 'k--', 'LineWidth', 1.2);
grid on;
ylabel('Pitch Angle \theta (deg)');
title(['Closed-Loop PID Response (+5^\circ Pitch Command) — ', fc_name]);
legend('Actual Pitch \theta(t)', 'Commanded Pitch \theta_{ref}', 'Location', 'SouthEast');

subplot(2,1,2);
plot(t, delta_e_deg, 'r', 'LineWidth', 1.8); hold on;
yline(-20, 'k:', 'LineWidth', 1.2);
yline(20, 'k:', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Elevator \delta_e (deg)');
legend('Elevator Deflection \delta_e(t)', '\pm20^\circ Actuator Limit', 'Location', 'SouthEast');