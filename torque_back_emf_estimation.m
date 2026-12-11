% =========================================================================
% ESTIMATION OF MOTOR TORQUE CONSTANT (Kt) AND BACK-EMF CONSTANT (Kb / Ke)
% =========================================================================
% Description:
%   This script loads the experimental characterization data saved in
%   'motor_characterization_data.csv', fits a linear model to the 
%   Torque-Current relationship, and extracts:
%     1. Torque Constant (Kt) in N*m/A
%     2. No-Load / Friction Current (I0) in A
%     3. Back-EMF Constant (Kb) in V/(rad/s) and V/RPM
%     4. Mean Squared Error (MSE) of the fits
% =========================================================================

clear; clc; close all;

%% 1. Load Characterization CSV
csvFileName = 'motor_characterization_data.csv';

if ~isfile(csvFileName)
    error('File "%s" not found. Please ensure the CSV is in the active MATLAB directory.', csvFileName);
end

data = readtable(csvFileName);

% Expected Columns:
%   PWM, Load_kg, Torque_Nm, Current_A, Speed_RPM, Speed_RadPerSec
current   = data.Current_A;           % Armature / supply current (A)
torque    = data.Torque_Nm;           % Output shaft torque (N*m)
speed_rpm = data.Speed_RPM;           % Angular velocity (RPM)
speed_rad = data.Speed_RadPerSec;     % Angular velocity (rad/s)

%% 2. Linear Regression on Torque vs. Current: tau = Kt * (I - I0)
% Rearranged: tau = p(1)*I + p(2)
%   Slope:     p(1) = Kt
%   Intercept: p(2) = -Kt * I0  ==>  I0 = -p(2) / p(1)
p_tau = polyfit(current, torque, 1);

Kt = p_tau(1);                % Torque constant (N*m/A)
I0 = -p_tau(2) / p_tau(1);    % Extrapolated no-load current (A)

% Calculate Mean Squared Error (MSE) for the torque fit
torque_pred = polyval(p_tau, current);
MSE_tau = mean((torque - torque_pred).^2);

%% 3. Back-EMF Constant Calculation
% In SI units, the theoretical Back-EMF constant equals the torque constant:
%   Kb (V / (rad/s)) = Kt (N*m/A)
Kb_SI = Kt; 

% Conversion to engineering units: V / RPM
%   Kb [V/RPM] = Kb [V/(rad/s)] * (2*pi / 60)
Kb_rpm = Kb_SI * (2 * pi / 60);

%% 4. Secondary Check: Speed vs. Current Linear Fit
% From the DC motor voltage equation: V = I*R + Kb*omega
% At constant effective voltage: omega = (V/Kb) - (R/Kb)*I
p_speed = polyfit(current, speed_rad, 1);
speed_pred = polyval(p_speed, current);

% Calculate Mean Squared Error (MSE) for the speed fit
MSE_speed = mean((speed_rad - speed_pred).^2);

%% 5. Display Estimated Parameters in Command Window
fprintf('====================================================\n');
fprintf('     DC MOTOR PARAMETER IDENTIFICATION RESULTS      \n');
fprintf('====================================================\n');
fprintf('Data Source:                     %s\n', csvFileName);
fprintf('Total Load Points Evaluated:     %d\n', length(current));
fprintf('----------------------------------------------------\n');
fprintf('Torque Constant (Kt):            %.4f N*m/A (%.2f mN*m/A)\n', Kt, Kt * 1000);
fprintf('Extrapolated No-Load Current (I0): %.4f A (%.1f mA)\n', I0, I0 * 1000);
fprintf('Torque Fit MSE:                  %.4e\n', MSE_tau);
fprintf('----------------------------------------------------\n');
fprintf('Back-EMF Constant (Kb, SI):      %.4f V / (rad/s)\n', Kb_SI);
fprintf('Back-EMF Constant (Kb, Eng):     %.6f V / RPM\n', Kb_rpm);
fprintf('Speed-Current Fit MSE:           %.4e\n', MSE_speed);
fprintf('====================================================\n');

%% 6. Plotting
figure('Name', 'Motor Parameter Identification', 'Position', [150, 150, 1050, 450]);

% --- Subplot 1: Torque vs. Current (Kt Identification) ---
subplot(1, 2, 1);
plot(current, torque, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'LineWidth', 1.2);
hold on;
i_range = linspace(min(min(current), max(0, I0)), max(current)*1.05, 100);
plot(i_range, polyval(p_tau, i_range), 'r--', 'LineWidth', 1.8);
grid on;
xlabel('Armature Current, I (A)', 'FontWeight', 'bold');
ylabel('Shaft Torque, \tau (N\cdotm)', 'FontWeight', 'bold');
title('Torque vs. Current (\tau - I)', 'FontWeight', 'bold');
legend('Measured Data', ...
       sprintf('\\tau = %.4f \\cdot I - %.4f (MSE = %.2e)', Kt, abs(p_tau(2)), MSE_tau), ...
       'Location', 'northwest');

% --- Subplot 2: Angular Velocity vs. Current (\omega - I) ---
subplot(1, 2, 2);
plot(current, speed_rad, 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b', 'LineWidth', 1.2);
hold on;
plot(i_range, polyval(p_speed, i_range), 'b--', 'LineWidth', 1.8);
grid on;
xlabel('Armature Current, I (A)', 'FontWeight', 'bold');
ylabel('Angular Velocity, \omega (rad/s)', 'FontWeight', 'bold');
title('Speed vs. Current (\omega - I)', 'FontWeight', 'bold');
legend('Measured Data', ...
       sprintf('\\omega = %.2f \\cdot I + %.2f (MSE = %.2e)', p_speed(1), p_speed(2), MSE_speed), ...
       'Location', 'northeast');

% Annotation box summarizing motor constants
% dim = [0.43, 0.02, 0.16, 0.12];
% annotationText = sprintf('K_t = %.4f N\\cdotm/A\nK_b = %.4f V/(rad/s)\nI_0 = %.3f A', Kt, Kb_SI, I0);
% annotation('textbox', dim, 'String', annotationText, 'FitBoxToText', 'on', ...
%            'BackgroundColor', [1 1 1], 'EdgeColor', [0.4 0.4 0.4]);