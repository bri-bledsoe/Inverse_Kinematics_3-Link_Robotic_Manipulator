# Inverse Kinematics for 3-Link Manipulator Simulation

This project simulates the transient free response of a three link manipulator and computes the change in joint angles required to move the end effector from a given start position to a desired end position using Jacobian based inverse kinematics.

## How to Run
NOTE: In order to run this simulation, you must install MATLAB's Symbolic Math Toolbox

### Option 1 (recommended for first run)
Run Inverse_Kinematics_Main and everything should work automatically
    - Produces plot of thetas and thetadots for transient free response and plot of manipulator at regular intervals for inverse kinematics

### Option 2 (manual execution)
Run the scripts in the following order:
1. Symbolic_Calculation
    - This script produces 4 functions:
        - M_function.m: Stores the mass matrix from the equations of motion
        - Combined_function.m: Stores the damping matrix, stiffness matrix, and Raleigh dissipation matrix
        - EEP_function.m: Stores the vector for the end-effector position
        - J_function.m: Stores the Jacobian matrix necessary for inverse kinematics

2. Transient_Free_Response
    - This script graphs the angular positions and velocity of each link on the manipulator assuming link 1 is closest to the stationary pivot/ground
    - Given initial condition can be changed through the "theta0" and "thetadot0" vectors/arrays defined at the beginning

3. Inverse_Kinematics
    - Plots manipulator at increments of 0.1 seconds until it reaches desired position
    - Desired position can be changed through "x_des" vector/array and initial conditions can be changed through "theta_current" vector/array