%% LQI (Integral LQR) Pitch Controller Design & Comparison with PID
clear; clc; close all;

% 1. Load aircraft parameters and state-space matrices
init_b747;

% 2. Build Augmented 5-State System for Integral Tracking:
%    x_aug = [u; w; q; theta; e_I], where de_I/dt = theta_ref - theta
A_aug = [A,       zeros(4,1);
        -C_siso,  0];
B_aug = [B; 0];

% Weights on [u, w, q, theta, integral(theta_ref - theta)] and elevator effort R
% Weight on u is 0 so LQR does not fight slow airspeed drift during pitch hold
Q_aug = diag([0, 0.01, 8.0, 25.0, 45.0]);
R     = 0.05;
K_aug = lqr(A_aug, B_aug, Q_aug, R);
Kx    = K_aug(1:4);   % State feedback gain vector [Ku, Kw, Kq, Ktheta]
Ki_lqr = K_aug(5);    % Integral error gain

fprintf('==================== LQI CONTROLLER GAINS ====================\n');
fprintf('Kx     = [%.4f, %.4f, %.4f, %.4f]\n', Kx(1), Kx(2), Kx(3), Kx(4));
fprintf('Ki_lqr = %.4f\n', Ki_lqr);

% 3. Closed-Loop LQI State-Space Model (Input: theta_ref, Output: [x; e_I])
A_cl_lqi = A_aug - B_aug * K_aug;
B_cl_lqi = [zeros(4,1); 1];
C_cl_lqi = eye(5);
D_cl_lqi = zeros(5,1);

theta_ref_deg = 5;
theta_ref_rad = deg2rad(theta_ref_deg);
t = 0:0.01:15;

sys_lqi = ss(A_cl_lqi, B_cl_lqi, C_cl_lqi, D_cl_lqi);
[x_aug_resp, ~] = step(sys_lqi * theta_ref_rad, t);

theta_lqr_deg   = rad2deg(x_aug_resp(:, 4));
u_lqr_rad       = -(x_aug_resp * K_aug');
delta_e_lqr_deg = rad2deg(u_lqr_rad);

info_lqr    = stepinfo(theta_lqr_deg, t, theta_ref_deg);
ess_lqr_pct = abs(theta_ref_deg - theta_lqr_deg(end)) / theta_ref_deg * 100;
de_peak_lqr = max(abs(delta_e_lqr_deg));

% 4. Recompute Tuned 2-DOF PID Response on Same Grid (keeps all gains in Workspace)
Kp = 3.2; Ki = 1.6; Kd = 2.6; Tf = 0.05;
N  = 1 / Tf; b = 0.65; c = 0;

G_plant = -tf(ss(A, B, C_siso, D_siso));
s       = tf('s');
C_ff    = b*Kp + Ki/s;
C_fb    = Kp + Ki/s + (Kd*s)/(Tf*s + 1);

T_cl_pid = minreal(C_ff * feedback(G_plant, C_fb));
U_cl_pid = minreal(C_ff * feedback(1, C_fb * G_plant));

[y_pid_rad, ~]  = step(T_cl_pid * theta_ref_rad, t);
[u_pid_rad, ~]  = step(U_cl_pid * theta_ref_rad, t);
theta_pid_deg   = rad2deg(y_pid_rad);
delta_e_pid_deg = -rad2deg(u_pid_rad);

info_pid    = stepinfo(theta_pid_deg, t, theta_ref_deg);
ess_pid_pct = abs(theta_ref_deg - theta_pid_deg(end)) / theta_ref_deg * 100;
de_peak_pid = max(abs(delta_e_pid_deg));

% 5. Print Side-by-Side Comparison Table (Ready for Report)
fprintf('\n================ PID vs. LQI COMPARISON (5 deg Step) ================\n');
fprintf('Metric                  |     PID     |     LQI     |    Target\n');
fprintf('---------------------------------------------------------------------\n');
fprintf('Rise Time Tr (s)        |   %6.3f    |   %6.3f    |   < 2.0 s\n', info_pid.RiseTime, info_lqr.RiseTime);
fprintf('Overshoot Mp (%%)        |   %6.2f    |   %6.2f    |   < 10.0 %%\n', info_pid.Overshoot, info_lqr.Overshoot);
fprintf('Settling Time Ts (s)    |   %6.3f    |   %6.3f    |   < 5.0-10.0 s\n', info_pid.SettlingTime, info_lqr.SettlingTime);
fprintf('Steady-State Error (%%)  |   %6.3f    |   %6.3f    |   < 2.0 %%\n', ess_pid_pct, ess_lqr_pct);
fprintf('Peak Elevator |de| (deg)|   %6.2f    |   %6.2f    |   <= 20.0 deg\n', de_peak_pid, de_peak_lqr);
fprintf('=====================================================================\n\n');

% 6. Plot Side-by-Side Comparison
figure('Name', 'PID vs LQI Pitch Control Comparison', 'NumberTitle', 'off');

subplot(2,1,1);
plot(t, theta_pid_deg, 'b--', 'LineWidth', 1.6); hold on;
plot(t, theta_lqr_deg, 'g-', 'LineWidth', 1.8);
yline(theta_ref_deg, 'k:', 'LineWidth', 1.2);
grid on;
ylabel('Pitch Angle \theta (deg)');
title(['PID vs. LQI Pitch Step Response (+5^\circ Command) — ', fc_name]);
legend('2-DOF PID', 'LQI (Integral LQR)', 'Commanded \theta_{ref}', 'Location', 'SouthEast');

subplot(2,1,2);
plot(t, delta_e_pid_deg, 'b--', 'LineWidth', 1.6); hold on;
plot(t, delta_e_lqr_deg, 'g-', 'LineWidth', 1.8);
yline(-20, 'r:', 'LineWidth', 1.2);
yline(20, 'r:', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Elevator \delta_e (deg)');
legend('PID Elevator \delta_e', 'LQI Elevator \delta_e', '\pm20^\circ Actuator Limit', 'Location', 'SouthEast');