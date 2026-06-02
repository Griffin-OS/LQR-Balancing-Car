clc; clear; close all;

%% ==================================================
% LQR Balancing Car
%
% Author : Griffin-OS
%
% Description:
% MATLAB simulation of an inverted pendulum
% balancing robot using LQR control.
%
% Features:
% - State-space modeling
% - LQR controller design
% - Discrete-time simulation
% - Input saturation
% - Animation visualization
%% ==================================================

%% 1) System Parameters
M = 1;        % Cart mass (kg)
m = 0.2;      % Equivalent pendulum mass (kg)
l = 0.3;      % Distance from pivot to pendulum center of mass (m)
g = 9.81;     % Gravitational acceleration (m/s^2)

%% 2) State-Space Model
% State definitions:
% x(1) = cart position
% x(2) = cart velocity
% x(3) = pendulum angle
% x(4) = pendulum angular velocity

A = [0 1 0 0;
     0 0 -m*g/M 0;
     0 0 0 1;
     0 0 (M+m)*g/(M*l) 0];

B = [0;
     1/M;
     0;
    -1/(M*l)];

%% 3) LQR Weighting Matrices
Q = diag([10 10 500 10]);   % Higher weight on pendulum angle
R = 0.01;                   % Control effort penalty

%% 4) Compute LQR Gain
K = lqr(A, B, Q, R);        % LQR feedback gain

disp('LQR gain K = ');
disp(K);

%% 5) Closed-Loop Stability Check
Acl = A - B*K;              % Closed-loop system matrix

disp('eig(A-BK) = ');
disp(eig(Acl));             % Closed-loop eigenvalues

%% 6) Simulation Parameters
dt = 0.01;                  % Simulation time step (s)
T  = 5;                     % Total simulation time (s)

t = 0:dt:T;                 % Time vector
N = length(t);              % Number of simulation steps

Ad = eye(4) + A*dt;         % Discrete-time state matrix
Bd = B*dt;                  % Discrete-time input matrix

u_max = 2;                  % Maximum actuator output

%% 7) Initial Conditions
x = zeros(4, N);            % State history
x(:,1) = [0; 0; deg2rad(5); 0];   % Initial state: 5 deg tilt

u = zeros(1, N-1);          % Control input history

%% 8) Discrete-Time Simulation Loop
for k = 1:N-1

    u(k) = -K * x(:,k);                    % LQR state feedback

    u(k) = max(min(u(k), u_max), -u_max);  % Input saturation

    x(:,k+1) = Ad*x(:,k) + Bd*u(k);        % Discrete state update

end

%% 9) State Response Plot
figure;

plot(t, x(1,:), 'LineWidth', 1.5); hold on;
plot(t, rad2deg(x(3,:)), 'LineWidth', 1.5);

grid on;
xlabel('Time (s)');
ylabel('Value');

legend('Cart position x (m)', ...
       'Pendulum angle \theta (deg)');

title('Closed-loop Response with LQR');

%% 10) Control Input Plot
figure;

plot(t(1:end-1), u, 'LineWidth', 1.5);

grid on;
xlabel('Time (s)');
ylabel('Control input u');

title('LQR Control Input');

%% 11) Simple Animation
% The cart is drawn as a rectangle.
% The pendulum is drawn as a line.

cart_w = 0.25;              % Cart width
cart_h = 0.12;              % Cart height
Ldraw  = l;                 % Pendulum drawing length

figure;

for k = 1:5:N               % Plot every 5 frames to speed up animation

    clf; hold on; grid on; axis equal;

    xc = x(1,k);            % Cart center position
    th = x(3,k);            % Pendulum angle

    % Ground line
    plot([-2 2], [0 0], 'k', 'LineWidth', 1.5);

    % Cart rectangle
    cart_x = xc - cart_w/2;
    cart_y = 0;

    rectangle('Position', [cart_x, cart_y, cart_w, cart_h], ...
              'Curvature', 0.1, ...
              'LineWidth', 1.5);

    % Pivot point
    px = xc;
    py = cart_h;

    % Pendulum tip position
    tipx = px + Ldraw*sin(th);
    tipy = py + Ldraw*cos(th);

    % Pendulum rod
    plot([px tipx], [py tipy], 'LineWidth', 2);

    % Pendulum mass
    plot(tipx, tipy, 'o', 'MarkerSize', 8, 'LineWidth', 1.5);

    % Display time and control input
    if k < N
        title(sprintf('t = %.2f s,  u = %.2f', t(k), u(max(k,1))));
    else
        title(sprintf('t = %.2f s', t(k)));
    end

    xlim([-1.5 1.5]);
    ylim([-0.1 0.8]);

    drawnow;

end