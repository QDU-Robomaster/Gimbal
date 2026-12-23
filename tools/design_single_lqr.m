% Identify J and b on the installed mechanism with https://github.com/QDU-Robomaster/SysID
% Replace the example values, set the actual Ts, and tune Q and R.
% State: [position error; velocity error], u = K*(reference-state).
J = 0.024;  % wheel_leg yaw PRBS, kg*m^2, command-torque fit
b = 0.0205; % wheel_leg yaw BUFF48-50, N*m*s/rad, command-torque fit
Ts = 0.002;
Q = diag([1.0, 0.005]); % Angle and angular-rate error weights
R = 1.0;               % Torque weight
A = [0, 1; 0, -b/J];
B = [0; 1/J];
sys_d = c2d(ss(A, B, eye(2), zeros(2,1)), Ts, 'zoh');
[K, P, poles] = dlqr(sys_d.A, sys_d.B, Q, R);
assert(all(abs(poles)<1), 'Nominal closed loop is not stable');
disp(K); disp(poles);
fprintf('            k_theta: %.8f\n            k_omega: %.8f\n', K(1), K(2));
% Replace only k_theta and k_omega under yaw.lqr in User/RobotConfig/wheel_leg.yaml.
