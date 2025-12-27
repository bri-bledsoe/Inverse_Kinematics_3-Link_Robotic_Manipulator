clear; clf; clc; close all;

% initial values and constants assuming no external torque
theta0 = [pi/4; pi/4; pi/4]; % rad
thetadot0 = [0; 0; 0]; % rad/s
x0 = [theta0; thetadot0];

dt = 1e-3; % s
runtime = 0:dt:50;

% use ode45 to numerically solve for theta 1-3 and thetadot 1-3
% theta_thetadot_vector has form [theta1; theta2; theta3; thetadot1; thetadot2; thetadot3]
[time_vector, theta_thetadot_vector] = ode45(@(t, X) dynamics(t, X), runtime, x0);

% extract theta and thetadot from ode45 output
theta = theta_thetadot_vector(:, 1:3);     
thetadot = theta_thetadot_vector(:, 4:6);

figure(1);
% open subplot to plot trajectory
subplot(2, 1, 1);
% plot thetas
plot(time_vector, theta, 'LineWidth', 2);
% axis labels and title
title('Theta_1, Theta_2, and Theta_3 for Given Initial Conditions');
xlabel('Time (s)');
ylabel('Angle (rad)');
% create legend
legend('theta_1', 'theta_2', 'theta_3', 'Location', 'best');
grid on;

% open subplot to plot trajectory
subplot(2, 1, 2);
% plot thetadots
plot(time_vector, thetadot, 'LineWidth', 2);
% axis labels and title
title('Thetadot_1, Thetadot_2, and Thetadot_3 for Given Initial Conditions');
xlabel('Time (s)');
ylabel('Angular Velocity (rad/s)');
% create legend
legend('thetadot_1', 'thetadot_2', 'thetadot_3', 'Location', 'best');
grid on;


function dxdt = dynamics(t, x)
    % x vector has form [theta1; theta2; theta3; thetadot1; thetadot2; thetadot3]
    thetadot = [x(4); x(5); x(6)];
    % calculations don't use t but t is passed to dynamics to avoid breaking the ode45 
    
    % call M_function saved from first script and assign theta values to mass matrix
    M = M_function(x(1), x(2), x(3));

    % call Combined_function saved from first script and assign theta values to Combined matrix (C + K + R)
    C = Combined_function(x(1), x(2), x(3), x(4), x(5), x(6));

    % solve for angular accel
    thetaddot = M \ -C;
    
    % output dxdt and ode45 will take care of updating thetadot
    dxdt = [thetadot; thetaddot];
end

