clc; clear; close all;

disp("Running Symbolic Calculation...");
run("Symbolic_Calculation.m");

disp("Running Transient Free Response...");
run("Transient_Free_Response.m");

disp("Running Inverse Kinematics...");
run("Inverse_Kinematics.m");

disp("All scripts completed.");
