m = 6; % kg
l = 0.4; % 40cm 
Ig = m*l^2/6;

M_inv = [1/m, 0, 0;
    0, 1/m, 0;
    0, 0,   1/Ig]

normals = [1, 0, 0;
    0, 1, 0;
    -1, 0, 0;
    0, -1, 0]';

r = [-0.2, 0.1, 0;
    0.1, -0.2, 0;
    0.2, -0.1, 0;
    -0.1, 0.2, 0]';

A = zeros(6);
A(1,4) = 1;
A(2,5) = 1;
A(3,6) = 1;

G = getG2D_frictionless(normals,r)
B = [zeros(3,3); M_inv]
% [x;y;theta;x_dot;y_dot;theta_dot]

% Q = eye(6); % 4x4 identify matrix
% R = .1 * eye(3);
% Q = diag([10, 10, 200, 50, 50, 200]);
% R = diag([0.01, 0.01, 0.25]);
% Q = diag([4, 4, 100, 25, 25, 100]);
% R = diag([0.05, 0.05, 0.5]);
% R = .0001 * eye(4); % means that there is very less weightage for effort
% Q = diag([1, 1, 25, 11, 11, 25]);
% R = diag([0.016, 0.016, 0.44]);
Q = diag([0.05, 0.05, 1.25, 0.55, 0.55, 1.25])
R = diag([0.01, 0.01,0.1])
A

% minimization
K = lqr(A,B,Q,R)

%% Simulate closed-loop system
tspan = 0:.001:10;
x0 = [0;0;0;0;0;0]; % initial condition
wr = [16; -16; pi+0.99*pi ;0;0;0]; % reference position