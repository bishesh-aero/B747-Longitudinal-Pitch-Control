%% Open-Loop Longitudinal Stability & Response Analysis
clear; clc; close all;

% 1. Load aircraft parameters and state-space matrices
init_b747;

% 2. Build state-space and transfer function models
sys_siso = ss(A, B, C_siso, D_siso);   % Input: delta_e (rad), Output: theta (rad)
sys_full = ss(A, B, C_full, D_full);   % Input: delta_e (rad), Output: [u; w; q; theta]
G_pitch  = tf(sys_siso);

fprintf('Open-Loop Pitch Transfer Function theta(s) / delta_e(s):\n');
display(G_pitch);

% 3. Figure 1: Pole-Zero Map (Short-Period & Phugoid Poles)
figure('Name', 'Open-Loop Pole-Zero Map', 'NumberTitle', 'off');
pzmap(sys_siso);
grid on;
title(['Open-Loop Pole-Zero Map — ', fc_name]);

% 4. Figure 2: Step Response to a -1 deg Elevator Deflection (Nose-Up)
% Negative elevator deflection (trailing-edge up) produces positive pitch-up
de_step_rad = deg2rad(-1);

% Short-term view (0 to 20 s) showing Short-Period transient
t_short = 0:0.05:20;
[y_short, ~] = step(sys_full * de_step_rad, t_short);

% Long-term view (0 to 300 s) showing slow Phugoid oscillation
t_long = 0:0.2:300;
[y_long, ~] = step(sys_full * de_step_rad, t_long);

figure('Name', 'Open-Loop Step Response (-1 deg Elevator)', 'NumberTitle', 'off');
subplot(2,1,1);
plot(t_short, rad2deg(y_short(:,4)), 'b', 'LineWidth', 1.5);
grid on;
ylabel('Pitch Angle \theta (deg)');
title(['Open-Loop Pitch Response to -1^\circ Elevator Step — ', fc_name]);
legend('Short-Term (0–20 s): Short-Period Dominated', 'Location', 'best');

subplot(2,1,2);
plot(t_long, rad2deg(y_long(:,4)), 'r', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Pitch Angle \theta (deg)');
legend('Long-Term (0–300 s): Lightly Damped Phugoid Oscillation', 'Location', 'best');

% 5. Figure 3: Frequency Response (Bode Plot)
figure('Name', 'Open-Loop Bode Plot', 'NumberTitle', 'off');
bode(G_pitch);
grid on;
title(['Open-Loop Bode Plot — ', fc_name]);

% 6. Figure 4: Root Locus (with sign inversion because M_delta_e < 0)
figure('Name', 'Root Locus', 'NumberTitle', 'off');
rlocus(-G_pitch);
grid on;
title(['Root Locus (Negative Feedback with Sign Inversion) — ', fc_name]);