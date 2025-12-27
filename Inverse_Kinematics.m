clear; clc;

%% Part C
% desired end-effector position
x_des = [0; 0.5];

% initial theta1, theta2, theta3 for robotic manipulator
theta_current = [pi/4; pi/4; pi/4]; 

% set time step and timeframe
dt = 0.01; % s
t_end = 1.0; % s
t = 0:dt:1.0;           
num_steps = length(t);

% plot every 0.1 seconds --> 10 steps
plot_increment = 0.1 / dt;  

% set initial position using end-effector matrix function from first script
x_start = EEP_function(theta_current(1), theta_current(2), theta_current(3));
x_current = x_start;

% initialize arrays to store past positions
theta_history = zeros(3, num_steps);
x_history = zeros(2, num_steps);


figure(2);
hold on;
title('Jacobian-Based Inverse Kinematics Plot to Desired Position');
xlabel('x position');
ylabel('y position');
axis equal;

for i = 1:num_steps
    % set initial values for theta and x and set values on each iteration
    theta_history(:, i) = theta_current;
    x_history(:, i) = x_current;

    % use linear interpolation to get x_target value for step (linear path is fastest)
    x_target = x_start + (x_des - x_start) * (t(i)/t_end);

    % calculate error in end-effector target vs current position
    x_error = x_target - x_current;

    % define Jacobian matrix using Jacobian matrix function from first script
    J = J_function(theta_current(1), theta_current(2), theta_current(3));

    % take inverse of J (use Moore-Penrose pseudoinverse function since not square)
    % n > m redundant case b/c x_des has 2 dimensions but there are 3 angles to change
    J_pseudoinverse = pinv(J);

    % transform x_error to theta_error using J_pesudoinverse
    theta_error = J_pseudoinverse * x_error;
    
    % update theta by adding the error correction
    theta_current = theta_current + theta_error;

    % calculate new end-effector position and update x_current using EEP matrix from first script again
    x_current = EEP_function(theta_current(1), theta_current(2), theta_current(3));

     if mod(i - 1, plot_increment) == 0 || i == num_steps % logic plots every 0.1 seconds
        % plots the robotic manipulator using the function defined below
        plot_robotic_manipulator(theta_current);
        
        % plot end-effector path (plots dashed line through linear path of end-effector)
        if i > 1
             plot(x_history(1, 1:i), x_history(2, 1:i), 'k--', 'LineWidth', 1);
        end
        drawnow;
    end
end

function plot_robotic_manipulator(theta)
        % set link length to 1 visually
        L1=1; L2=1; L3=1;

        % absolute position vectors based on current theta (structure from 1st script)
        x1 = [L1 * cos(theta(1)); L1 * sin(theta(1))];
        x2 = x1 + [L2 * cos(theta(1) + theta(2)); L2 * sin(theta(1) + theta(2))];
        x3 = x2 + [L3 * cos(theta(1) + theta(2) + theta(3)); L3 * sin(theta(1) + theta(2) + theta(3))];

        % collect x and y coordinates into convenient format with zeros for original frame 
        x_coords = [0, x1(1), x2(1), x3(1)];
        y_coords = [0, x1(2), x2(2), x3(2)];

        % plot links
        plot(x_coords, y_coords, 'r-', 'LineWidth', 1.5);
        
        % plot joints and origin of original frame
        plot(x_coords, y_coords, 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'k');
        
        % plot end-effector in different color to track motion
        plot(x3(1), x3(2), 'gx', 'MarkerSize', 8, 'LineWidth', 2);
end