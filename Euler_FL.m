% % Quadrotor Feedback Linearization + LQR Simulation
% % Based on: Journal of Intelligent & Robotic Systems (2021) 101: 7
% % DOI: 10.1007/s10846-020-01265-2
% 
% clear; clc; close all;
% 
% 1. System Parameters 
params.g = 9.81;              % Gravity (m/s^2)
params.m = 0.460;             % Mass (kg)
params.Ix = 2.24e-3;          % Inertia x (kg*m^2)
params.Iy = 2.90e-3;          % Inertia y (kg*m^2)
params.Iz = 5.30e-3;          % Inertia z (kg*m^2)
params.L  = 0.127;            % Arm length (m) - estimated from similar frames

% Simulation settings
T_total = 30;                 % Total time (s)
dt = 0.01;                    % Sampling time [cite: 432]
time = 0:dt:T_total;

% 2. Control Design (LQR Gains) 
% The paper applies LQR to chains of integrators (Eq. 32).
% Inner loop structure: State = [error; derivative_error; integral_error]

% -- Altitude (z) --
A_z = [0 1 0; 0 0 0; 1 0 0]; B_z = [0; 1; 0];
Q_z = diag([2e6, 7.5e2, 6e4]); R_z = 1;
%Q_z = diag([85, 30, 30]); R_z = 1;
K_z = lqr(A_z, B_z, Q_z, R_z);

%-- Roll (phi) --
A_phi = [0 1 0; 0 0 0; 1 0 0]; B_phi = [0; 1; 0];
%Q_phi = diag([6e4, 7.5e2, 2e6]);
Q_phi = diag([2e6, 7.5e2, 6e4]);
R_phi = 1;
K_phi = lqr(A_phi, B_phi, Q_phi, R_phi);

% -- Pitch (theta) --
A_theta = [0 1 0; 0 0 0; 1 0 0]; B_theta = [0; 1; 0];
Q_theta = diag([2e6, 7.5e2, 6e4]);R_theta = 1;
% Q_theta = diag([6e4, 7.5e2, 2e6]); R_theta = 1;
K_theta = lqr(A_theta, B_theta, Q_theta, R_theta);

% -- Yaw (psi) --
A_psi = [0 1 0; 0 0 0; 1 0 0]; B_psi = [0; 1; 0];
%Q_psi = diag([7.5e3, 1e5, 50]); R_psi = 1;
Q_psi = diag([7.5e3, 50, 1e5]); R_psi = 1;
K_psi = lqr(A_psi, B_psi, Q_psi, R_psi);


% K_z = [500, 1,1];% [4.152670929086249e+02,39.755932712203446,1.414213562373093e+03]
% K_phi = [500, 1,1]; %[4.152670929086249e+02,39.755932712203446,1.414213562373093e+03]
% K_theta = [500, 1,1]; %[4.152670929086249e+02,39.755932712203446,1.414213562373093e+03]
% K_psi = [100, 1,1]; %[1.374812597421894e+02,18.026716824879070,3.162277660168393e+02]


% -- Outer Loop (X and Y Position) -- 
% Linearized double integrator dynamics for position
A_pos = [0 1 0; 0 0 0; 1 0 0];
B_pos = [0; 1; 0];
% B_pos = [0; params.g; 0]; % Input is angle (approx accel)

% Q_x = diag([75, 2.55, 0.75]);
% R_x = 1;
% K_x = lqr(A_pos, B_pos, Q_x, R_x);
% 
% Q_y = diag([75, 2.55, 0.75]); 
% R_y = 1;
% K_y = lqr(A_pos, B_pos, Q_y, R_y);
Q_x = diag([30, 1, 0.001]); R_x = 1;
%Q_x = diag([30, 0.001, 6]); R_x = 25;
K_x = lqr(A_pos, B_pos, Q_x, R_x);

Q_y = diag([30, 1, 0.001]); R_y = 1;
%Q_y = diag([30, 0.001, 6]); R_y = 25;
%Q_y = diag([75, 10, 5]); R_y = 5;
K_y = lqr(A_pos, B_pos, Q_y, R_y);

% K_x = [5, 3.5,0];
% K_y = [5, 3.5,0];

% Store gains in structure
ctrl.K_z = K_z; ctrl.K_phi = K_phi; ctrl.K_theta = K_theta; ctrl.K_psi = K_psi; % Works as intended check.
ctrl.K_x = K_x; ctrl.K_y = K_y;

% 3. Simulation Initialization
% State vector: x = [x y z phi theta psi dx dy dz p q r]'
x0 = zeros(12,1); 
x_curr = x0;

% Integral error states (for LQR integral action)
int_err = zeros(6,1); % [z, phi, theta, psi, x, y]

% Data logging
history.time = time;
history.state = zeros(length(time), 12);
history.ref = zeros(length(time), 4); % x, y, z, psi references

% 4. Main Loop
disp('Starting Simulation...');
for i = 1:length(time)
    t = time(i);

    % --- Define References (Trajectory) ---
    % Step inputs similar to Fig 3 [cite: 464]
    % ref.x = 0; ref.y = 0; ref.z = 0; ref.psi = 0;
    % if t > 2, ref.z = 3; end      % Step height to 3m
    % if t > 5, ref.x = 3; end      % Step X to 3m
    % if t > 10, ref.psi = deg2rad(45); end % Yaw step

    %--- Trajectory Generation (Waypoints) ---
    %1. Hover at (0,0,0) for 2s
    ref.x = 0; ref.y = 0; ref.z = 0; ref.psi = 0;

    % 2. Ascend to 3m (2s - 7s)
    if t >= 2 && t < 7
        ref.z = 3;

    % 3. Trace Square (Side 1): Move X to 3m (7s - 12s)
    elseif t >= 7 && t < 12
        ref.z = 3; ref.x = 3; ref.psi=deg2rad(45);

    % 4. Trace Square (Side 2): Move Y to 3m (12s - 17s)
    elseif t >= 12 && t < 17
        ref.z = 3; ref.x = 3; ref.y = 3;

    % 5. Trace Square (Side 3): Move X back to 0 (17s - 22s)
    elseif t >= 17 && t < 22
        ref.z = 3; ref.x = 0; ref.y = 3;

    % 6. Trace Square (Side 4): Move Y back to 0 (22s - 27s)
    elseif t >= 22 && t < 27
        ref.z = 3; ref.x = 0; ref.y = 0;

    % 7. Land (27s+)
    elseif t >= 27
        ref.z = 0; ref.x = 0; ref.y = 0;
    end


    % R = 5; 
    %         w = 0.5; % rad/s
    %         vz = 0.2; % m/s
    % 
    %         if t < 20
    %             ref.x = R * cos(w*t);
    %             ref.y = R * sin(w*t);
    %             ref.z = 1 + vz * t; 
    % 
    %             % Calculate Psi to face "Forward" along the path
    %             % Psi should align with the tangent vector
    %             vx = -R * w * sin(w*t);
    %             vy =  R * w * cos(w*t);
    %             ref.psi = atan2(vy, vx);
    %         else
    %             % Hover at top
    %             ref.x = R * cos(w*20);
    %             ref.y = R * sin(w*20);
    %             ref.z = 1 + vz * 20;
    %             ref.psi = 0;
    %         end

    % --- Control Step ---
    [u, int_err, ref_angles] = quad_controller(x_curr, ref, int_err, params, ctrl, dt);

    % --- Dynamics Step (RK4 Integration) ---
    k1 = quad_dynamics(x_curr, u, params);
    k2 = quad_dynamics(x_curr + 0.5*dt*k1, u, params);
    k3 = quad_dynamics(x_curr + 0.5*dt*k2, u, params);
    k4 = quad_dynamics(x_curr + dt*k3, u, params);

    x_next = x_curr + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);

    % Update loop variables
    x_curr = x_next;
    history.state(i,:) = x_curr';
    history.ref(i,:) = [ref.x, ref.y, ref.z, ref.psi];
    history.ref_att(i,:) = ref_angles; % Log computed roll/pitch refs
end

% 5. Plotting Results
plot_results(history);

function [u_actual, int_err_next, ref_att] = quad_controller(x, ref, int_err, p, c, dt)
    % Extracts states
    % x_vec: [x y z phi theta psi dx dy dz p q r]
    pos = x(1:3); att = x(4:6); vel = x(7:9); rates = x(10:12);
    phi = att(1); theta = att(2); psi = att(3);

    % 1. Outer Loop (Position Control) -> Generates Angle References
    % Eq. 45 in the paper [cite: 326]

    % Errors
    e_x = pos(1) - ref.x;
    e_y = pos(2) - ref.y;

    % Update Integrators
    int_err_next = int_err;
    int_err_next(5) = int_err(5) + e_x * dt; % X integral
    int_err_next(6) = int_err(6) + e_y * dt; % Y integral

    % LQR Control Law for Position (Virtual Inputs ux, uy)
    % Note: State for LQR is [error; velocity; integral]
    u_x_virt = -c.K_x * [e_x; vel(1); int_err_next(5)];
    u_y_virt = -c.K_y * [e_y; vel(2); int_err_next(6)];

    % Convert virtual inputs to Roll/Pitch references using Rotation Matrix (Eq 45)
    % The paper rotates the control effort by Yaw (psi)
    R_psi = [cos(psi) sin(psi); -sin(psi) cos(psi)];
    refs_bf = R_psi * [u_x_virt; u_y_virt]; % Body frame refs

    % IMPORTANT: Relation between accel and angle (Eq 43-44)
    % accel_x ~ g * theta; accel_y ~ -g * phi
    theta_ref = refs_bf(1) / p.g; 
    phi_ref   = -refs_bf(2) / p.g;

    % Saturation limits (Paper mentions constraints |phi| < pi/2)
    % limit = deg2rad(20); 
    % phi_ref = max(min(phi_ref, limit), -limit);
    % theta_ref = max(min(theta_ref, limit), -limit);

    ref_att = [phi_ref, theta_ref];

    % 2. Inner Loop (Altitude & Attitude) -> Feedback Linearization

    % Errors
    e_z = pos(3) - ref.z;
    e_phi = phi - phi_ref;
    e_theta = theta - theta_ref;
    e_psi = psi - ref.psi;

    % Update Integrators
    int_err_next(1) = int_err(1) + e_z * dt;
    int_err_next(2) = int_err(2) + e_phi * dt;
    int_err_next(3) = int_err(3) + e_theta * dt;
    int_err_next(4) = int_err(4) + e_psi * dt;

    % Linear Inputs v (Eq 34) [cite: 290]
    % These 'v' are the desired accelerations for the linearized chains
    v_z     = -c.K_z     * [e_z; vel(3); int_err_next(1)];
    v_phi   = -c.K_phi   * [e_phi; rates(1); int_err_next(2)];
    v_theta = -c.K_theta * [e_theta; rates(2); int_err_next(3)];
    v_psi   = -c.K_psi   * [e_psi; rates(3); int_err_next(4)];

    v_in = [v_z; v_phi; v_theta; v_psi];

    % 3. Inverse Dynamics (Feedback Linearization)
    % Calculates actual U = [Thrust, Tau_phi, Tau_theta, Tau_psi]
    % Formula: u = inv(Lambda) * (v - b) (Eq 28)

    % Precompute trig
    cphi = cos(phi); sphi = sin(phi);
    ctth = cos(theta); stth = sin(theta);
    ttth = tan(theta);

    % Decoupling Matrix Lambda (Eq 26) [cite: 233]
    % Note: m (mass) and Inertias are in the denominator of the paper's matrix 
    % because the paper defines dynamics as m*a = ... 
    % Here we define Lambda based on u inputs directly affecting accelerations.

    % Reconstructing Lambda based on Eq 26 and dynamics (Eq 111-114)
    Lambda = zeros(4,4);
    Lambda(1,1) = (cphi * ctth) / p.m;      % Thrust to Z-accel relation

    % Rotational terms (simplified diagonal approximation for clarity, 
    % strictly Eq 26 includes coupling)
    Lambda(2,2) = 1/p.Ix; 
    Lambda(3,3) = 1/p.Iy;
    Lambda(4,4) = 1/p.Iz;

    % Since Eq 26 is complex, we use the standard inversion logic often used 
    % alongside Eq 36 for Thrust.

    % Total Thrust T (Eq 36) [cite: 319]
    % We add v_z (desired vertical accel) to gravity compensation
    % T = m * (g + v_z) / (cos(phi)*cos(theta))
    U1 = p.m * (p.g + v_z) / (cphi * ctth);

    % Torques (Eq 114 rearranged)
    % Tau = I * v_ang + w x (I*w)
    % We neglect gyroscopic cross-terms (w x Iw) for the linearizing input v 
    % as they are often small, or we can add them back for full SFL.
    % Here we use the direct mapping:
    U2 = v_phi * p.Ix;
    U3 = v_theta * p.Iy;
    U4 = v_psi * p.Iz;

    u_actual = [U1; U2; U3; U4];
end

% function [u_actual, int_err_next, ref_att] = quad_controller(x, ref, int_err, p, c, dt)
%     % x_vec: [x y z phi theta psi dx dy dz p q r]
%     pos = x(1:3); att = x(4:6); vel = x(7:9); rates = x(10:12);
%     phi = att(1); theta = att(2); psi = att(3);
% 
%     % 1. Outer Loop (Position Control)
%     e_pos_world = [pos(1) - ref.x; 
%                    pos(2) - ref.y];
% 
%     % Update Integrators for X and Y
%     int_err_next = int_err;
%     int_err_next(5) = int_err(5) + e_pos_world(1) * dt;
%     int_err_next(6) = int_err(6) + e_pos_world(2) * dt;
% 
%     % Calculate Virtual Accelerations (World Frame)
%     ax_world = -c.K_x * [e_pos_world(1); vel(1); int_err_next(5)];
%     ay_world = -c.K_y * [e_pos_world(2); vel(2); int_err_next(6)];
% 
%     % Rotate World Accelerations to Body Frame (Alignment)
%     % This ensures that if the drone is turned 90 deg, "Forward" is still "X"
%     R_world_to_body = [cos(psi)  sin(psi); 
%                       -sin(psi)  cos(psi)];
%     accel_body = R_world_to_body * [ax_world; ay_world];
% 
%     % Convert to Target Angles (Critical Step)
%     % Physics: ax_body = g * sin(theta) -> theta_ref = ax/g
%     % Physics: ay_body = -g * sin(phi)  -> phi_ref = -ay/g
%     theta_ref = accel_body(1) / p.g; 
%     phi_ref   = -accel_body(2) / p.g;
% 
%     % Saturate to avoid gimbal lock/instability
%     limit = deg2rad(25);
%     phi_ref = max(min(phi_ref, limit), -limit);
%     theta_ref = max(min(theta_ref, limit), -limit);
%     ref_att = [phi_ref, theta_ref];
% 
%     % 2. Inner Loop (Altitude & Attitude)
%     % Errors
%     e_z = pos(3) - ref.z;
%     e_phi = phi - phi_ref;
%     e_theta = theta - theta_ref;
%     e_psi = psi - ref.psi;
% 
%     % Update Integrators
%     int_err_next(1) = int_err(1) + e_z * dt;
%     int_err_next(2:4) = int_err(2:4) + [e_phi; e_theta; e_psi] * dt;
% 
%     % Linear Control Inputs (v)
%     v_z     = -c.K_z     * [e_z; vel(3); int_err_next(1)];
%     v_phi   = -c.K_phi   * [e_phi; rates(1); int_err_next(2)];
%     v_theta = -c.K_theta * [e_theta; rates(2); int_err_next(3)];
%     v_psi   = -c.K_psi   * [e_psi; rates(3); int_err_next(4)];
% 
%     % 3. Inverse Dynamics (Feedback Linearization)
%     % Total Thrust (Eq. 36)
%     % Adds gravity compensation and desired acceleration
%     U1 = p.m * (p.g + v_z) / (cos(phi) * cos(theta));
% 
%     % Body Torques (Eq. 114)
%     % maps desired angular accel (v) to motor torques (U)
%     U2 = v_phi * p.Ix;
%     U3 = v_theta * p.Iy;
%     U4 = v_psi * p.Iz;
% 
%     u_actual = [U1; U2; U3; U4];
% end
% 



function dx = quad_dynamics(x, u, p)
    % States
    % x: [x y z phi theta psi dx dy dz p q r]
    vel = x(7:9);
    att = x(4:6);
    omega = x(10:12);

    phi = att(1); theta = att(2); psi = att(3);

    % Inputs
    T = u(1);          % Thrust
    tau = u(2:4);      % Moments

    % Rotation Matrix (Body to Inertial) Z-Y-X [cite: 122]
    R = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
         cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
         -sin(theta),         sin(phi)*cos(theta),                              cos(phi)*cos(theta)];

    % 1. Translational Dynamics (Eq 2) [cite: 112]
    % F = R * [0;0;T] - [0;0;m*g]
    F_gravity = [0; 0; -p.m * p.g];
    F_thrust = R * [0; 0; T];
    accel = (F_gravity + F_thrust) / p.m;

    % 2. Rotational Dynamics (Eq 4) [cite: 114]
    % I * w_dot = -w x (I * w) + tau
    I = diag([p.Ix, p.Iy, p.Iz]);
    omega_dot = I \ (cross(-omega, I * omega) + tau);

    % 3. Angle Rates (Eq 3) [cite: 113]
    % Relationship between Euler rates and Body rates
    % T_mat maps body rates (p,q,r) to Euler rates (dphi, dtheta, dpsi)
    T_mat = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
             0, cos(phi),            -sin(phi);
             0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

    att_dot = T_mat * omega;

    % Output Derivative
    dx = [vel; att_dot; accel; omega_dot];
end

% function plot_results(h)
%     figure('Color','w');
% 
%     subplot(3,2,1);
%     plot(h.time, h.state(:,1), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, h.ref(:,1), 'r--', 'LineWidth', 1.5);
%     ylabel('X Position (m)'); grid on; legend('Actual','Ref');
%     title('Outer Loop Position Tracking');
% 
%     subplot(3,2,2);
%     plot(h.time, h.state(:,2), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, h.ref(:,2), 'r--', 'LineWidth', 1.5);
%     ylabel('Y Position (m)'); grid on; legend('Actual','Ref');
%     title('Outer Loop Position Tracking');
%     % 
%     % subplot(3,2,3);
%     % plot(h.time, h.state(:,3), 'b', 'LineWidth', 1.5); hold on;
%     % plot(h.time, h.ref(:,3), 'r--', 'LineWidth', 1.5);
%     % ylabel('X Position (m)'); grid on; legend('Actual','Ref');
%     % title('Outer Loop Position Tracking');
% 
%     subplot(3,2,3);
%     plot(h.time, h.state(:,3), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, h.ref(:,3), 'r--', 'LineWidth', 1.5);
%     ylabel('Altitude Z (m)'); grid on;
%     title('Inner Loop Altitude Tracking');
% 
%     subplot(3,2,4);
%     plot(h.time, rad2deg(h.state(:,4)), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, rad2deg(h.ref_att(:,1)), 'g--', 'LineWidth', 1.5);
%     ylabel('Roll Angle (deg)'); xlabel('Time (s)'); grid on;
%     legend('Actual','Generated Ref');
%     title('Inner Loop Attitude Tracking');
% 
% 
%     subplot(3,2,5);
%     plot(h.time, rad2deg(h.state(:,5)), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, rad2deg(h.ref_att(:,2)), 'g--', 'LineWidth', 1.5);
%     ylabel('Pitch Angle (deg)'); xlabel('Time (s)'); grid on;
%     legend('Actual','Generated Ref');
%     title('Inner Loop Attitude Tracking');
% 
%     subplot(3,2,6);
%     plot(h.time, rad2deg(h.state(:,6)), 'b', 'LineWidth', 1.5); hold on;
%     plot(h.time, rad2deg(h.ref(:,4)), 'g--', 'LineWidth', 1.5);
%     ylabel('Pitch Angle (deg)'); xlabel('Time (s)'); grid on;
%     legend('Actual','Generated Ref');
%     title('Inner Loop Attitude Tracking')
% 
% 
% x = h.state(:,1); y = h.state(:,2); z = h.state(:,3);
%     phi = h.state(:,4); theta = h.state(:,5);
%     x_ref = h.ref(:,1); y_ref = h.ref(:,2); z_ref = h.ref(:,3);
%     phi_ref = h.ref_att(:,1); theta_ref = h.ref_att(:,2);
%     t = h.time;
% 
%     figure('Color','w', 'Name', 'Trajectory Analysis', 'Position', [100 100 1200 800]);
% 
%     % 1. 3D Trajectory Plot
%     subplot(2,2,[1 3]); % Left side large plot
%     plot3(x, y, z, 'b-', 'LineWidth', 2); hold on;
%     plot3(x_ref, y_ref, z_ref, 'r--', 'LineWidth', 1.5);
% 
%     % Draw the square corners for context
%     corners = [0 0 3; 3 0 3; 3 3 3; 0 3 3; 0 0 3];
%     plot3(corners(:,1), corners(:,2), corners(:,3), 'ko', 'MarkerFaceColor','g');
% 
%     grid on; axis equal;
%     xlabel('X (m)'); ylabel('Y (m)'); zlabel('Height (m)');
%     title('3D Flight Path: Ascend -> Square -> Land');
%     legend('Actual Path', 'Reference', 'Waypoints');
%     view(45, 30); % Set viewing angle
% 
%     % 2. Horizontal Tracking (X and Y)
%     subplot(2,2,2);
%     plot(t, x, 'b', 'LineWidth', 1.5); hold on;
%     plot(t, x_ref, 'r--', 'LineWidth', 1.5);
%     plot(t, y, 'g', 'LineWidth', 1.5); 
%     plot(t, y_ref, 'm--', 'LineWidth', 1.5);
%     ylabel('Position (m)'); grid on;
%     legend('X Actual', 'X Ref', 'Y Actual', 'Y Ref', 'Location', 'Best');
%     title('Horizontal Position Tracking (Square Trace)');
% 
%     % 3. Altitude Tracking
%     subplot(2,2,4);
%     yyaxis left
%     plot(t, z, 'b', 'LineWidth', 1.5); hold on;
%     plot(t, z_ref, 'k--', 'LineWidth', 1.5);
%     ylabel('Altitude Z (m)');
%     ylim([-0.5 4]);
% 
%     yyaxis right
%     plot(t, rad2deg(phi), 'Color', [0.8 0.8 0.8]); hold on;
%     plot(t, rad2deg(theta), 'Color', [0.6 0.6 0.6]);
%     ylabel('Attitude (deg)');
%     legend('Z Actual', 'Z Ref', 'Roll', 'Pitch', 'Location', 'Best');
%     title('Altitude & Attitude Stabilization');
%     grid on;

%end

function plot_results(h)
    t = h.time;
    
    % Figure 1: X Position Tracking
    figure('Name', 'X Position Tracking', 'Color', 'w');
    plot(t, h.state(:,1), 'b', 'LineWidth', 2); hold on;
    plot(t, h.ref(:,1), 'r--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('X Position (m)');
    title('Outer Loop: X-Axis Tracking'); grid on;
    legend('Actual', 'Reference');

    % Figure 2: Y Position Tracking
    figure('Name', 'Y Position Tracking', 'Color', 'w');
    plot(t, h.state(:,2), 'b', 'LineWidth', 2); hold on;
    plot(t, h.ref(:,2), 'r--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Y Position (m)');
    title('Outer Loop: Y-Axis Tracking'); grid on;
    legend('Actual', 'Reference');

    % Figure 3: Altitude (Z) Tracking
    figure('Name', 'Altitude Tracking', 'Color', 'w');
    plot(t, h.state(:,3), 'b', 'LineWidth', 2); hold on;
    plot(t, h.ref(:,3), 'r--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Altitude (m)');
    title('Inner Loop: Z-Axis (Altitude)'); grid on;
    legend('Actual', 'Reference');

    % Figure 4: Roll Angle Performance
    figure('Name', 'Roll Attitude', 'Color', 'w');
    plot(t, rad2deg(h.state(:,4)), 'b', 'LineWidth', 2); hold on;
    plot(t, rad2deg(h.ref_att(:,1)), 'g--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Roll (deg)');
    title('Inner Loop: Roll Angle Tracking'); grid on;
    legend('Actual', 'Generated Ref');

    % Figure 5: Pitch Angle Performance
    figure('Name', 'Pitch Attitude', 'Color', 'w');
    plot(t, rad2deg(h.state(:,5)), 'b', 'LineWidth', 2); hold on;
    plot(t, rad2deg(h.ref_att(:,2)), 'g--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Pitch (deg)');
    title('Inner Loop: Pitch Angle Tracking'); grid on;
    legend('Actual', 'Generated Ref');

    % Figure 6: Yaw Angle Performance
    figure('Name', 'Yaw Attitude', 'Color', 'w');
    plot(t, rad2deg(h.state(:,6)), 'b', 'LineWidth', 2); hold on;
    plot(t, rad2deg(h.ref(:,4)), 'r--', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Yaw (deg)');
    title('Inner Loop: Yaw Angle Tracking'); grid on;
    legend('Actual', 'Reference');

    % Figure 7: 3D Trajectory Visualization
    figure('Name', '3D Trajectory', 'Color', 'w');
    plot3(h.state(:,1), h.state(:,2), h.state(:,3), 'b', 'LineWidth', 2); hold on;
    plot3(h.ref(:,1), h.ref(:,2), h.ref(:,3), 'r--', 'LineWidth', 1);
    % Mark Waypoints
    corners = [0 0 3; 3 0 3; 3 3 3; 0 3 3; 0 0 3];
    plot3(corners(:,1), corners(:,2), corners(:,3), 'go', 'MarkerFaceColor','g');
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('Complete 3D Flight Path'); grid on; axis equal;
    view(3); % Standard 3D view
end

%%

% % Quadrotor Feedback Linearization Verification
% clear; clc; close all;
% 
% % 1. System Parameters 
% params.g = 9.81;              
% params.m = 0.460;             
% params.Ix = 2.24e-3;          
% params.Iy = 2.90e-3;          
% params.Iz = 5.30e-3;          
% 
% % Simulation settings
% T_total = 2; % Keep simulation short as open-loop double integrators grow unbounded              
% dt = 0.01;                    
% time = 0:dt:T_total;
% 
% % 2. Simulation Initialization
% % State vector: x = [x y z phi theta psi dx dy dz p q r]'
% x0 = zeros(12,1); 
% x_curr = x0;
% 
% % Data logging
% history.time = time;
% history.state = zeros(length(time), 12);
% history.v = zeros(length(time), 4); 
% 
% disp('Starting Open-Loop Feedback Linearization Simulation...');
% for i = 1:length(time)
%     t = time(i);
% 
%     % --- 1. Define Synthetic Linear Inputs (v) ---
%     % We are commanding a constant acceleration.
%     % If the system is linear, the output should be a perfect parabola (0.5 * a * t^2)
%     v_z = 1;     % Command 1 m/s^2 vertical acceleration
%     v_phi = 0.5; % Command 0.5 rad/s^2 roll acceleration
%     v_theta = 0; % Keep pitch 0
%     v_psi = 0;   % Keep yaw 0
% 
%     history.v(i,:) = [v_z, v_phi, v_theta, v_psi];
% 
%     % --- 2. Feedback Linearization (Inverse Dynamics) ---
%     % Extracts current attitude
%     phi = x_curr(4); theta = x_curr(5);
%     cphi = cos(phi); ctth = cos(theta);
% 
%     % Apply transformation to calculate physical inputs U
%     U1 = params.m * (params.g + v_z) / (cphi * ctth);
%     U2 = v_phi * params.Ix;
%     U3 = v_theta * params.Iy;
%     U4 = v_psi * params.Iz;
% 
%     u = [U1; U2; U3; U4];
% 
%     % --- 3. Dynamics Step (RK4 Integration) ---
%     k1 = quad_dynamics(x_curr, u, params);
%     k2 = quad_dynamics(x_curr + 0.5*dt*k1, u, params);
%     k3 = quad_dynamics(x_curr + 0.5*dt*k2, u, params);
%     k4 = quad_dynamics(x_curr + dt*k3, u, params);
% 
%     x_next = x_curr + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
% 
%     % Update loop variables
%     x_curr = x_next;
%     history.state(i,:) = x_curr';
% end
% 
% % --- Plotting Results against Theoretical Linear Response ---
% t = history.time;
% z_actual = history.state(:,3);
% phi_actual = history.state(:,4);
% 
% % Theoretical double integrator response: x(t) = 0.5 * v * t^2
% z_theory = 0.5 * 1 * t.^2; 
% phi_theory = 0.5 * 0.5 * t.^2;
% 
% figure('Color','w', 'Name', 'Feedback Linearization Verification');
% 
% subplot(2,1,1);
% plot(t, z_actual, 'b', 'LineWidth', 2); hold on;
% plot(t, z_theory, 'r--', 'LineWidth', 2);
% ylabel('Altitude Z (m)'); xlabel('Time (s)');
% legend('Nonlinear Plant Response', 'Theoretical Linear Integrator', 'Location', 'Best');
% title('Verification of Altitude Linearization (\Sigma \approx \int\int v_z dt)');
% grid on;
% 
% subplot(2,1,2);
% plot(t, phi_actual, 'b', 'LineWidth', 2); hold on;
% plot(t, phi_theory, 'r--', 'LineWidth', 2);
% ylabel('Roll Angle \phi (rad)'); xlabel('Time (s)');
% legend('Nonlinear Plant Response', 'Theoretical Linear Integrator', 'Location', 'Best');
% title('Verification of Attitude Linearization (\phi \approx \int\int v_\phi dt)');
% grid on;
% 
% % --- Subfunctions ---
% function dx = quad_dynamics(x, u, p)
%     % States: [x y z phi theta psi dx dy dz p q r]
%     vel = x(7:9);
%     att = x(4:6);
%     omega = x(10:12);
% 
%     phi = att(1); theta = att(2); psi = att(3);
%     T = u(1); tau = u(2:4);      
% 
%     % Rotation Matrix (Body to Inertial) Z-Y-X
%     R = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
%          cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
%          -sin(theta),         sin(phi)*cos(theta),                              cos(phi)*cos(theta)];
% 
%     % Translational Dynamics 
%     F_gravity = [0; 0; -p.m * p.g];
%     F_thrust = R * [0; 0; T];
%     accel = (F_gravity + F_thrust) / p.m;
% 
%     % Rotational Dynamics 
%     I = diag([p.Ix, p.Iy, p.Iz]);
%     omega_dot = I \ (cross(-omega, I * omega) + tau);
% 
%     % Angle Rates
%     T_mat = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
%              0, cos(phi),            -sin(phi);
%              0, sin(phi)/cos(theta), cos(phi)/cos(theta)];
%     att_dot = T_mat * omega;
% 
%     dx = [vel; att_dot; accel; omega_dot];
% end

%%

% % Inner-Outer Loop Feedback Linearization for Quadrotor
% % Based on Martins et al. (2022)
% clear; clc; close all;
% 
% % 1. System Parameters (From Table 1)
% params.g = 9.81;              % Gravity (m/s^2)
% params.m = 0.460;             % Mass (kg)
% params.Ix = 2.24e-3;          % Inertia x (kg*m^2)
% params.Iy = 2.90e-3;          % Inertia y (kg*m^2)
% params.Iz = 5.30e-3;          % Inertia z (kg*m^2)
% 
% % Simulation settings
% T_total = 25;                 
% dt = 0.01;                    
% time = 0:dt:T_total;
% 
% % 2. LQR Control Design (For the linearized chains of integrators)
% % The paper transforms the dynamics into chains of two integrators[cite: 228, 299].
% % Integral action is added, making the LQR state: [error; velocity; integral_error][cite: 230].
% A_chain = [0 1 0; 0 0 0; 1 0 0]; 
% B_chain = [0; 1; 0];
% 
% % Inner Loop LQR Gains (Altitude and Attitude)
% Q_inner = diag([6e4, 7.5e2, 2e6]); R_inner = 1;
% K_z     = lqr(A_chain, B_chain, diag([30, 1, 85]), 1);
% K_phi   = lqr(A_chain, B_chain, Q_inner, R_inner);
% K_theta = lqr(A_chain, B_chain, Q_inner, R_inner);
% K_psi   = lqr(A_chain, B_chain, diag([7.5e3, 50, 1e5]), 1);
% 
% % Outer Loop LQR Gains (X and Y Position)
% Q_outer = diag([6, 1e-3, 30]); R_outer = 25;
% K_x = lqr(A_chain, B_chain, Q_outer, R_outer);
% K_y = lqr(A_chain, B_chain, Q_outer, R_outer);
% 
% % 3. Simulation Initialization
% % State: x = [x y z phi theta psi dx dy dz p q r]'
% x_curr = zeros(12,1); 
% int_err = zeros(6,1); % Integrators: [z, phi, theta, psi, x, y]
% 
% history.time = time;
% history.state = zeros(length(time), 12);
% history.ref = zeros(length(time), 4); % x, y, z, psi refs
% 
% disp('Starting Simulation...');
% for i = 1:length(time)
%     t = time(i);
% 
%     % --- Trajectory Generation ---
%     ref.x = 0; ref.y = 0; ref.z = 0; ref.psi = 0;
%     if t > 2,  ref.z = 2; end      
%     if t > 5,  ref.x = 3; end      
%     if t > 10, ref.y = 3; end 
%     if t > 15, ref.psi = 0.1 * (t-15); end % Ramp yaw
% 
%     % Extract current states
%     pos = x_curr(1:3); att = x_curr(4:6); vel = x_curr(7:9); rates = x_curr(10:12);
%     phi = att(1); theta = att(2); psi = att(3);
% 
%     % --- OUTER LOOP: Zero Dynamics Control ---
%     e_x = pos(1) - ref.x;
%     e_y = pos(2) - ref.y;
%     int_err(5) = int_err(5) + e_x * dt;
%     int_err(6) = int_err(6) + e_y * dt;
% 
%     % Eq 39: Linear control input v_out [cite: 305]
%     v_x = -K_x * [e_x; vel(1); int_err(5)];
%     v_y = -K_y * [e_y; vel(2); int_err(6)];
%     v_out = [v_x; v_y];
% 
%     % Eq 35 & 37: Outer loop Feedback Linearization [cite: 270, 294]
%     Lambda_out = params.g * [cos(psi), sin(psi); 
%                              sin(psi), -cos(psi)];
%     u_out = Lambda_out \ v_out; % u_out = inv(Lambda_out) * v_out
% 
%     % Eq 47 & 48: Roll and Pitch Reference Computation 
%     phi_ref = asin(u_out(2));
%     theta_ref = asin(u_out(1) / cos(phi_ref));
% 
%     % Saturate angle references to avoid singularities
%     limit = pi/3;
%     phi_ref = max(min(phi_ref, limit), -limit);
%     theta_ref = max(min(theta_ref, limit), -limit);
% 
%     % --- INNER LOOP: Attitude and Altitude Control ---
%     e_z = pos(3) - ref.z;
%     e_phi = phi - phi_ref;
%     e_theta = theta - theta_ref;
%     e_psi = psi - ref.psi;
% 
%     int_err(1) = int_err(1) + e_z * dt;
%     int_err(2) = int_err(2) + e_phi * dt;
%     int_err(3) = int_err(3) + e_theta * dt;
%     int_err(4) = int_err(4) + e_psi * dt;
% 
%     % Eq 23: Linear control input v_in [cite: 242]
%     v_z     = -K_z     * [e_z; vel(3); int_err(1)];
%     v_phi   = -K_phi   * [e_phi; rates(1); int_err(2)];
%     v_theta = -K_theta * [e_theta; rates(2); int_err(3)];
%     v_psi   = -K_psi   * [e_psi; rates(4); int_err(4)];
% 
%     % Eq 20 & 21: Inner loop Feedback Linearization (Inverse Dynamics) [cite: 212, 214]
%     % Derived from inverting the decoupling matrix to find physical inputs u_in
%     U1 = params.m * (params.g + v_z) / (cos(phi) * cos(theta)); % Thrust with gravity compensation
%     U2 = v_phi * params.Ix;   % Roll moment
%     U3 = v_theta * params.Iy; % Pitch moment
%     U4 = v_psi * params.Iz;   % Yaw moment
%     u_in = [U1; U2; U3; U4];
% 
%     % --- DYNAMICS & INTEGRATION ---
%     k1 = quad_dynamics(x_curr, u_in, params);
%     k2 = quad_dynamics(x_curr + 0.5*dt*k1, u_in, params);
%     k3 = quad_dynamics(x_curr + 0.5*dt*k2, u_in, params);
%     k4 = quad_dynamics(x_curr + dt*k3, u_in, params);
% 
%     x_curr = x_curr + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
% 
%     history.state(i,:) = x_curr';
%     history.ref(i,:) = [ref.x, ref.y, ref.z, ref.psi];
% end
% 
% % Plotting Output
% figure('Color','w');
% subplot(2,2,1); plot(time, history.state(:,1), time, history.ref(:,1),'--'); title('X Position'); grid on;
% subplot(2,2,2); plot(time, history.state(:,2), time, history.ref(:,2),'--'); title('Y Position'); grid on;
% subplot(2,2,3); plot(time, history.state(:,3), time, history.ref(:,3),'--'); title('Altitude (Z)'); grid on;
% subplot(2,2,4); plot(time, history.state(:,6), time, history.ref(:,4),'--'); title('Yaw Angle'); grid on;
% 
% function dx = quad_dynamics(x, u, p)
%     % Nonlinear Quadrotor Dynamics (Eq 7)
%     vel = x(7:9); att = x(4:6); omega = x(10:12);
%     phi = att(1); theta = att(2); psi = att(3);
%     T = u(1); tau = u(2:4);      
% 
%     R = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
%          cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
%          -sin(theta),         sin(phi)*cos(theta),                              cos(phi)*cos(theta)];
% 
%     accel = ([0; 0; -p.m * p.g] + R * [0; 0; T]) / p.m;
%     I = diag([p.Ix, p.Iy, p.Iz]);
%     omega_dot = I \ (cross(-omega, I * omega) + tau);
% 
%     T_mat = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
%              0, cos(phi),            -sin(phi);
%              0, sin(phi)/cos(theta), cos(phi)/cos(theta)];
%     att_dot = T_mat * omega;
%     dx = [vel; att_dot; accel; omega_dot];
% end

%%
% % Feedback Linearization: Transform to Linear Controllable System
% % Verify that nonlinear quadrotor becomes: dx = A*x + B*v
% 
% clear; clc; close all;
% 
% % 1. System Parameters
% params.g = 9.81;
% params.m = 0.460;
% params.Ix = 2.24e-3;
% params.Iy = 2.90e-3;
% params.Iz = 5.30e-3;
% 
% % Simulation settings
% T_total = 5;
% dt = 0.001;
% time = 0:dt:T_total;
% 
% % 2. Define the Linear System (after feedback linearization)
% % State x = [x, y, z, phi, theta, psi, dx, dy, dz, p, q, r]' (12 states)
% % Virtual input v = [v_x, v_y, v_z, v_phi, v_theta, v_psi]' (6 inputs)
% %
% % After feedback linearization, the system becomes:
% % d/dt[pos] = vel
% % d/dt[vel] = [v_x, v_y, v_z]'  (via feedback linearization)
% % d/dt[att] = f(att, omega)      (Euler angle kinematics, UNCHANGED)
% % d/dt[omega] = [v_phi, v_theta, v_psi]' (via feedback linearization)
% %
% % Note: Euler angle kinematics are still nonlinear!
% % But the position and attitude dynamics become linear in v.
% 
% % For a fully LINEAR system without Euler singularities, use either:
% % - Quaternion representation (4 params instead of 3)
% % - Small angle approximation
% % Here we'll use small angle approximation for simplicity
% 
% % --- Small Angle Approximation ---
% % For small angles: sin(θ) ≈ θ, cos(θ) ≈ 1
% % Then Euler kinematics become: w_dot = omega (linear!)
% 
% % 3. Initialize state (near equilibrium for small angle assumption)
% x_curr = zeros(12,1);
% x_curr(3) = 1; % Start at 1m altitude
% 
% % 4. Virtual control inputs (constant for testing)
% v_in = [0.1; 0.05; 0; 0.0; 0.0; 0];  % [v_x, v_y, v_z, v_phi, v_theta, v_psi]
% 
% history.time = time;
% history.state = zeros(length(time), 12);
% history.state_linearized = zeros(length(time), 12);
% 
% disp('Comparing Feedback Linearization vs Linear Model...');
% for i = 1:length(time)
%     t = time(i);
% 
%     % Extract states
%     pos = x_curr(1:3);
%     att = x_curr(4:6);
%     vel = x_curr(7:9);
%     omega = x_curr(10:12);
%     phi = att(1);
%     theta = att(2);
%     psi = att(3);
% 
%     % ===== FEEDBACK LINEARIZATION =====
%     % Compute physical inputs from virtual inputs v using inverse dynamics
%     U1 = params.m * (params.g + v_in(3)) / (cos(phi)*cos(theta) + eps);
%     U2 = v_in(4) * params.Ix;
%     U3 = v_in(5) * params.Iy;
%     U4 = v_in(6) * params.Iz;
%     u_physical = [U1; U2; U3; U4];
% 
%     % Integrate nonlinear dynamics with linearized control
%     k1 = quad_dynamics(x_curr, u_physical, params);
%     k2 = quad_dynamics(x_curr + 0.5*dt*k1, u_physical, params);
%     k3 = quad_dynamics(x_curr + 0.5*dt*k2, u_physical, params);
%     k4 = quad_dynamics(x_curr + dt*k3, u_physical, params);
%     x_curr = x_curr + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
% 
%     % Store nonlinear result
%     history.state(i,:) = x_curr';
% 
%     % ===== LINEARIZED SYSTEM (Small angle approximation) =====
%     % After feedback linearization, the system should be:
%     % dx = A*x + B*v
%     % where A is block diagonal integrators, B selects the virtual inputs
% 
%     % For small angles near zero:
%     % [x_dot]        [0  I] [x  ]   [0]
%     % [x_ddot]     = [0  0] [dx ] + [I] * v_x
%     % Similar for y, z, and attitude
% 
%     A_lin = [zeros(6,6), eye(6);           % position and attitude kinematic coupling
%              zeros(6,6), zeros(6,6)];      % no damping, pure integrators
% 
%     B_lin = [zeros(6,6);                   % virtual inputs don't directly affect positions
%              eye(6)];                       % virtual inputs directly accelerate velocities/rates
% 
%     % But this is incomplete because Euler kinematics couple attitude to angular rates
%     % For the TRUE linear system, use this form instead:
% 
%     % Define the ACTUAL linearized dynamics (with Euler angle kinematics)
%     T_mat = [1, sin(att(1))*tan(att(2)), cos(att(1))*tan(att(2));
%              0, cos(att(1)),            -sin(att(1));
%              0, sin(att(1))/cos(att(2)), cos(att(1))/cos(att(2))];
% 
%     % In small angle approximation: T_mat ≈ I
%     T_mat_small = eye(3);
% 
%     % Linearized state: x = [x, y, z, phi, theta, psi, dx, dy, dz, p, q, r]'
%     % dx/dt = [
%     %   dx, dy, dz,                     % position rate = velocity
%     %   T_mat * [p, q, r]',             % attitude rate = euler kinematics
%     %   v_x, v_y, v_z,                 % velocity acceleration from v_in
%     %   v_phi, v_theta, v_psi          % angular acceleration from v_in
%     % ]'
% history.time = time;
% history.state = zeros(length(time), 12);
% history.state_linearized = zeros(length(time), 12);
%     % This is still nonlinear due to T_mat. For pure linearity, use small angle:
%     x_lin = x_curr;
%     dx_lin = zeros(12,1);
%     dx_lin(1:3) = x_lin(7:9);                              % pos_dot = vel
%     dx_lin(4:6) = T_mat_small * x_lin(10:12);             % att_dot = omega (small angle)
%     dx_lin(7:9) = v_in(1:3);                              % vel_dot = v_in
%     dx_lin(10:12) = v_in(4:6);                            % omega_dot = v_in
% 
%     x_curr_lin = x_curr_lin + dt * dx_lin;
%     history.state_linearized(i,:) = x_curr_lin';
% end
% 
% % ===== CONTROLLABILITY ANALYSIS =====
% % System after feedback linearization (small angle):
% % [x y z phi theta psi dx dy dz p q r]' = [x1 x2 x3 x4 x5 x6 x7 x8 x9 x10 x11 x12]'
% % v = [v_x v_y v_z v_phi v_theta v_psi]'
% %
% % dx1 = x7      dx7 = v_x
% % dx2 = x8      dx8 = v_y
% % dx3 = x9      dx9 = v_z
% % dx4 = x10     dx10 = v_phi
% % dx5 = x11     dx11 = v_theta
% % dx6 = x12     dx12 = v_psi
% 
% % Build A and B matrices (small angle approximation)
% A_system = zeros(12, 12);
% A_system(1:6, 7:12) = eye(6);  % pos_dot = vel, att_dot = omega
% 
% B_system = zeros(12, 6);
% B_system(7:12, 1:6) = eye(6);  % vel_dot = v, omega_dot = v
% 
% % Compute controllability matrix
% C = B_system;
% for k = 1:11
%     C = [C, A_system^k * B_system];
% end
% 
% rank_C = rank(C);
% fprintf('\n=== CONTROLLABILITY ANALYSIS ===\n');
% fprintf('System rank: %d (should be 12 for full controllability)\n', rank_C);
% fprintf('Rank of controllability matrix: %d / 12\n', rank_C);
% 
% if rank_C == 12
%     disp('✓ System is FULLY CONTROLLABLE');
% else
%     disp('✗ System is NOT controllable');
% end
% 
% fprintf('\nA matrix (linearized system):\n');
% disp(A_system);
% fprintf('\nB matrix (virtual input mapping):\n');
% disp(B_system);
% 
% % Plotting
% figure('Color','w');
% subplot(3,2,1); 
% plot(time, history.state(:,1), 'b', 'LineWidth', 1.5); 
% title('X Position'); grid on; ylabel('m');
% 
% subplot(3,2,2); 
% plot(time, history.state(:,2), 'b', 'LineWidth', 1.5); 
% title('Y Position'); grid on; ylabel('m');
% 
% subplot(3,2,3); 
% plot(time, history.state(:,3), 'b', 'LineWidth', 1.5); 
% title('Z Position'); grid on; ylabel('m');
% 
% subplot(3,2,4); 
% plot(time, history.state(:,4), time, history.state(:,5), time, history.state(:,6), 'LineWidth', 1.5); 
% title('Attitude (Roll, Pitch, Yaw)'); legend('φ', 'θ', 'ψ'); grid on; ylabel('rad');
% 
% subplot(3,2,5); 
% plot(time, history.state(:,7), time, history.state(:,8), time, history.state(:,9), 'LineWidth', 1.5);
% title('Velocity'); legend('v_x', 'v_y', 'v_z'); grid on; ylabel('m/s');
% 
% subplot(3,2,6); 
% plot(time, history.state(:,10), time, history.state(:,11), time, history.state(:,12), 'LineWidth', 1.5);
% title('Angular Rates'); legend('p', 'q', 'r'); grid on; ylabel('rad/s');
% 
% sgtitle('Feedback Linearization: Nonlinear Dynamics Driven by Linear Virtual Input');
% 
% function dx = quad_dynamics(x, u, p)
%     vel = x(7:9); att = x(4:6); omega = x(10:12);
%     phi = att(1); theta = att(2); psi = att(3);
%     T = u(1); tau = u(2:4);
% 
%     R = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi) - cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi) + sin(phi)*sin(psi);
%          cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi) + cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi) - sin(phi)*cos(psi);
%          -sin(theta),         sin(phi)*cos(theta),                              cos(phi)*cos(theta)];
% 
%     accel = ([0; 0; -p.m * p.g] + R * [0; 0; T]) / p.m;
%     I = diag([p.Ix, p.Iy, p.Iz]);
%     omega_dot = I \ (cross(-omega, I * omega) + tau);
% 
%     T_mat = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
%              0, cos(phi),            -sin(phi);
%              0, sin(phi)/cos(theta), cos(phi)/cos(theta)];
%     att_dot = T_mat * omega;
%     dx = [vel; att_dot; accel; omega_dot];
% end
