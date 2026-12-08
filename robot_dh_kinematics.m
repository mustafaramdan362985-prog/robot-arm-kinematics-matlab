%% DH-Parameters Using Symbolic Math Toolbox
% Author: Robot Kinematics Calculator
% Date: 2026

%% Clear workspace completely
clear; clc; close all;

fprintf('Starting D-H Parameter Calculation...\n\n');

%% Check if Symbolic Math Toolbox is available
try
    syms test_var
    clear test_var
    fprintf('✓ Symbolic Math Toolbox is available\n\n');
catch
    error('✗ Symbolic Math Toolbox is NOT installed. Please install it first.');
end

%% Define symbolic variables for DH parameters
syms theta_sym d_sym alpha_sym a_sym real

%% Standard DH Transformation Matrix
% T = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
DH_matrix = [cos(theta_sym), -cos(alpha_sym)*sin(theta_sym),  sin(alpha_sym)*sin(theta_sym),  a_sym*cos(theta_sym);
             sin(theta_sym),  cos(alpha_sym)*cos(theta_sym), -sin(alpha_sym)*cos(theta_sym),  a_sym*sin(theta_sym);
             0,               sin(alpha_sym),                 cos(alpha_sym),                  d_sym;
             0,               0,                              0,                               1];

fprintf('✓ Standard DH matrix created\n');

%% Define joint variables
syms theta1 theta2 theta3 theta4 theta5 real
syms L1 L2 L3 L5 real

fprintf('✓ Joint variables defined\n\n');

%% Link 1: Transformation Matrix
fprintf('Computing Link 1...\n');
T1 = subs(DH_matrix, [a_sym, alpha_sym, d_sym, theta_sym], [0, pi/2, L1, theta1]);

%% Link 2: Transformation Matrix
fprintf('Computing Link 2...\n');
T2 = subs(DH_matrix, [a_sym, alpha_sym, d_sym, theta_sym], [L2, 0, 0, theta2]);

%% Link 3: Transformation Matrix
fprintf('Computing Link 3...\n');
T3 = subs(DH_matrix, [a_sym, alpha_sym, d_sym, theta_sym], [L3, 0, 0, theta3]);

%% Link 4: Transformation Matrix
fprintf('Computing Link 4...\n');
T4 = subs(DH_matrix, [a_sym, alpha_sym, d_sym, theta_sym], [0, pi/2, 0, theta4]);

%% Link 5: Transformation Matrix
fprintf('Computing Link 5...\n');
T5 = subs(DH_matrix, [a_sym, alpha_sym, d_sym, theta_sym], [0, 0, L5, theta5]);

fprintf('\n✓ All link matrices created\n\n');

%% Compute Total Transformation Matrix (Base to End-Effector)
fprintf('Computing total transformation T_0_5...\n');
fprintf('This may take a moment...\n\n');

T_total = T1 * T2 * T3 * T4 * T5;
T_total = simplify(T_total);

fprintf('✓ Total transformation computed\n\n');

%% Substitute numerical values for link lengths (in cm)
fprintf('Substituting link lengths:\n');
fprintf('  L1 = 10.25 cm\n');
fprintf('  L2 = 9.00 cm\n');
fprintf('  L3 = 9.00 cm\n');
fprintf('  L5 = 6.25 cm\n\n');

T_numeric = subs(T_total, [L1, L2, L3, L5], [10.25, 9, 9, 6.25]);

%% Set all joint angles to zero
fprintf('Setting all joint angles to zero...\n\n');
q_values = [0, 0, 0, 0, 0];
T_final = subs(T_numeric, [theta1, theta2, theta3, theta4, theta5], q_values);

%% Extract end-effector position
pos_x = double(T_final(1, 4));
pos_y = double(T_final(2, 4));
pos_z = double(T_final(3, 4));

%% Display Results
fprintf('════════════════════════════════════════════\n');
fprintf('           RESULTS SUMMARY\n');
fprintf('════════════════════════════════════════════\n\n');

fprintf('End-Effector Position at Zero Configuration:\n');
fprintf('  X = %.4f cm\n', pos_x);
fprintf('  Y = %.4f cm\n', pos_y);
fprintf('  Z = %.4f cm\n\n', pos_z);

fprintf('Complete Transformation Matrix T_0_5:\n');
disp(vpa(T_final, 5));

fprintf('════════════════════════════════════════════\n\n');

%% Create 3D Visualization
try
    figure('Name', 'Robot End-Effector Position', 'Position', [100, 100, 800, 600]);
    
    % Plot base
    plot3(0, 0, 0, 'bs', 'MarkerSize', 20, 'MarkerFaceColor', 'b', 'LineWidth', 2);
    hold on;
    
    % Plot end-effector
    plot3(pos_x, pos_y, pos_z, 'ro', 'MarkerSize', 20, 'MarkerFaceColor', 'r', 'LineWidth', 2);
    
    % Draw line connecting base to end-effector
    plot3([0, pos_x], [0, pos_y], [0, pos_z], 'k--', 'LineWidth', 1.5);
    
    % Add text labels
    text(0, 0, 0, '  Base', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'b');
    text(pos_x, pos_y, pos_z, '  End-Effector', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'r');
    
    % Format plot
    grid on;
    axis equal;
    xlabel('X (cm)', 'FontSize', 14, 'FontWeight', 'bold');
    ylabel('Y (cm)', 'FontSize', 14, 'FontWeight', 'bold');
    zlabel('Z (cm)', 'FontSize', 14, 'FontWeight', 'bold');
    title('5-DOF Robot at Zero Configuration', 'FontSize', 16, 'FontWeight', 'bold');
    legend('Base', 'End-Effector', 'Location', 'best', 'FontSize', 12);
    view(45, 30);
    
    % Set axis limits for better visualization
    max_val = max(abs([pos_x, pos_y, pos_z])) * 1.2;
    axis([-max_val, max_val, -max_val, max_val, -5, max_val]);
    
    fprintf('✓ 3D visualization created\n\n');
catch ME
    fprintf('⚠ Visualization skipped: %s\n\n', ME.message);
end

fprintf('════════════════════════════════════════════\n');
fprintf('Script completed successfully! ✓\n');
fprintf('════════════════════════════════════════════\n');
