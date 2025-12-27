
clear; clf; clc; close all;
% code calculates dynamics equations and matrices once and stores them in
% separate .m files so the calculation only has to be done once to be
% accessed by the other scripts

% define useful symbols and variables
syms L1 L2 L3 m1 m2 m3 k1 k2 k3 c1 c2 c3 x1dot x2dot x3dot theta1 theta2 theta3 thetadot1 thetadot2 thetadot3 thetaddot1 thetaddot2 thetaddot3
assume([L1 L2 L3 m1 m2 m3 k1 k2 k3 c1 c2 c3 x1dot x2dot x3dot theta1 theta2 theta3 thetadot1 thetadot2 thetadot3 thetaddot1 thetaddot2 thetaddot3], 'real');

theta = [theta1; theta2; theta3];
thetadot = [thetadot1; thetadot2; thetadot3];
thetaddot = [thetaddot1; thetaddot2; thetaddot3];

% absolute position vectors
x1 = [L1 * cos(theta1); L1 * sin(theta1)];
x2 = x1 + [L2 * cos(theta1 + theta2); L2 * sin(theta1 + theta2)];
x3 = x2 + [L3 * cos(theta1 + theta2 + theta3); L3 * sin(theta1 + theta2 + theta3)];

% velocity vectors defined using chain rule where jacobian defines
% dx/dtheta and thetadot is dtheta/dt so jacobian * thetadot = dx/dtheta * dtheta/dt = dx/dt = xdot 
% (method of derivatives for code taken from Lecture 22-26.pdf)
x1dot = jacobian(x1, theta) * thetadot;
x2dot = jacobian(x2, theta) * thetadot;
x3dot = jacobian(x3, theta) * thetadot;

% calculate kinetic energy
T = 1/2 * m1 * dot(x1dot, x1dot) + 1/2 * m2 * dot(x2dot, x2dot) + 1/2 * m3 * dot(x3dot, x3dot);

% calculate potential energy assuming no gravity
V = 1/2 * k1 * theta1^2 + 1/2 * k2 * theta2^2 + 1/2 * k3 * theta3^2;

% calculate raleigh dissipation function
R = 1/2 * c1 * thetadot1^2 + 1/2 * c2 * thetadot2^2 + 1/2 * c3 * thetadot3^2;

% initialize 3x1 vector for EOM
EOM = sym(zeros(3, 1));

% calculate EOM
theta_vars = {theta1, theta2, theta3};
thetadot_vars = {thetadot1, thetadot2, thetadot3};

for i = 1:3
    T_thetadot = diff(T, thetadot_vars{i});
    
    dT_thetadot = 0;
    for j = 1:3
        % d/dt(dT/thetadot) = Summation_j ( dT/dtheta_j * dtheta_j/dt +
        % dT/dthetadot_j * dthetadot_j/dt)
        dT_thetadot = dT_thetadot + diff(T_thetadot, theta_vars{j}) * thetadot(j)...
                       + diff(T_thetadot, thetadot_vars{j}) * thetaddot(j);
    end

    T_theta = diff(T, theta_vars{i});

    V_theta = diff(V, theta_vars{i});

    R_thetadot = diff(R, thetadot_vars{i});
    
    EOM(i) = simplify(dT_thetadot - T_theta + V_theta + R_thetadot);
end

% define matrices for EOM 
% M(theta)*thetaddot + C(theta,thetadot)*thetadot + K(theta) + R(thetadot) = 0
M_matrix = jacobian(EOM, thetaddot);
K_matrix = sym(zeros(3, 1));
R_matrix = sym(zeros(3, 1));

for i = 1:3
    K_matrix(i) = diff(V, theta_vars{i});
    R_matrix(i) = diff(R, thetadot_vars{i});
end

% Combined_matrix = C(theta,thetadot)*thetadot + K(theta) + R(thetadot)
Combined_matrix = simplify(EOM - M_matrix*thetaddot);

%% Saving Relevant Data to Use for Integration and Inverse Kinematics
% define constants
constants = {L1, L2, L3, m1, m2, m3, k1, k2, k3, c1, c2, c3};
constants_values = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

% end-effector position vector and Jacobian matrix
end_position_vector = [x3(1); x3(2)];
J_matrix = jacobian(end_position_vector, theta);

% sub constant values into matrices
M_numeric = subs(M_matrix, constants, constants_values);
Combined_numeric = subs(Combined_matrix, constants, constants_values);
end_position_numeric = subs(end_position_vector, constants, constants_values);
J_numeric = subs(J_matrix, constants, constants_values);

% define character arrays for saving matrices
theta_inputs = {theta1, theta2, theta3};
all_inputs = {theta1, theta2, theta3, thetadot1, thetadot2, thetadot3};

% save all matrices as functions
matlabFunction(M_numeric, 'File', 'M_function', 'Vars', theta_inputs); 
matlabFunction(Combined_numeric, 'File', 'Combined_function', 'Vars', all_inputs);
matlabFunction(end_position_numeric, 'File', 'EEP_function', 'Vars', theta_inputs); 
matlabFunction(J_numeric, 'File', 'J_function', 'Vars', theta_inputs); 