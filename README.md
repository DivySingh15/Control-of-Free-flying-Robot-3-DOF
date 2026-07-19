# Control-of-Free-flying-Robot-3-DOF
Linear Quadratic Regulator algorithm based position and orientation control simulation in matlab.

1. INTRODUCTION: 
In this project we create a MATLAB simulation of an autonomous robot with three 
degrees of freedom (3-DOF) that can execute movement commands in a microgravity 
environment. When the robot receives a command, it will navigate on its own from its  
docking station to the target location, automatically calculating the path. 
 
Once the closed-loop operational cycle gets the target position and orientation, it calculates 
the error using live sensor data. Using this error, it determines the thruster forces needed to 
reduce the error. This cycle continues until the error is almost zero. 
 
The control algorithm we are using is the Linear Quadratic Regulator. This popular and 
effective algorithm stabilizes systems by finding the best balance between performance and 
control effort. After completing the MATLAB simulation of the 3-DOF robot, we also 
implemented our model physically for a single-DOF closed-loop orientation control system. 
 
Project Motivation: 
The main idea behind this project is inspired by NASA’s Astrobee, a cube-shaped flying 
robot that works alongside astronauts inside the International Space Station (ISS). In space, 
astronauts spend a lot of their time on small, repetitive daily tasks such as checking air 
quality, searching for lost tools, and moving cargo. NASA created Astrobee to handle these 
routine chores, allowing astronauts to focus on important science experiments. 
Using this concept, our project employs MATLAB to create a virtual simulation of a similar 
space robot. In the simulation, we will keep things simple and only move the robot from its 
docking station to its target position and orientation. By simulating this system, we can 
examine the unique challenges of space robotics, such as how a robot can float, steer, and 
move itself using small air thrusters in zero gravity without drifting away. 

2.  State-Space Formulation 
Before designing the LQR,  we start by expressing the robot's dynamics as a linear 
state-space system of the standard form: 
                                                          ẋ = Ax + Bu     
                                                           
 2.1  State Vector 
The system state is represented by a 6-element column vector that captures the robot's 
complete kinematic state at any instant: 
                                           X = [x;  y;  θ;  ẋ;  ẏ;  θ̇]     
 
 
#Symbol State Variable Physical Meaning 
x-Position  Robot's displacement along the X-axis  
y-Position  Robot's displacement along the Y-axis  
θ-Orientation Robot's yaw angle about the Z-axis  
ẋ-Velocity  Rate of change of X-position  
ẏ-Velocity  Rate of change of Y-position 
θ̇-Angular Velocity Rate of change of yaw angle  
 
2.2 System Matrices: A and B 
In a frictionless, zero-gravity environment, the position states simply integrate their 
respective velocity states. There is no natural damping. This yields the following A matrix 
(dynamics) and B matrix (input coupling): 
 
% System Parameter 
m  = 6;          % mass (kg) 
l  = 0.4;        % side length (m) 
Ig = m*l^2/6;    % Moment of inertia about Z-axis (kg·m²) 
% Inverse mass matrix  
M_inv = [1/m,  0,   0  ; 
          0,  1/m,  0  ; 
          0,   0,  1/Ig]; 
% State matrix 
A = zeros(6); 
A(1,4) = 1;   % dx/dt = ẋ 
A(2,5) = 1;   % dy/dt = ẏ 
A(3,6) = 1;   % dθ/dt = θ̇ 
 
% Input Matrix 
  B = [zeros(3,3);
  M_inv ]; 
  
                                                                       
The resulting 6×6 A matrix is a double integrator structure — each translational and 
rotational axis behaves like two cascaded integrators. This is the standard model for an 
unconstrained rigid body in free space. 
 
3. LQR Controller Design: 
 
To solve the control problem we use Linear Quadratic Regulator: This helps us to find the 
state-feedback gain matrix K such that the control law u = –K·e minimizes the 
infinite-horizon cost function: 
J = ∫₀^∞  (xᵀ Q x  +  uᵀ R u)  dt 

where Q penalizes state deviations (how far the robot is from the target), and R penalizes 
control effort (how much thruster force is used). Tuning Q and R is the primary design knob – 
a larger Q makes the system respond faster at the cost of more fuel; a larger R conserves fuel 
but slows the response. 

3.1 Weighting Matrix Selection 

For this simulation, the weighting matrices were chosen as: 
Q = diag([0.05, 0.05, 1.25, 0.55, 0.55, 1.25]); 
R = diag([0.01, 0.01,0.1]);

The Q matrix is set to diag([0.05, 0.05, 1.25, 0.55, 0.55, 1.25]). The high values of 1.25 on 
yaw angle (θ) and yaw rate (θ̇) tell the controller that fixing the robot's rotation is the most 
important job — it will work hard to reach the correct heading and stop any unwanted 
spinning. The medium values of 0.55 on translational velocities (ẋ, ẏ) make the robot slow 
down smoothly before reaching its target instead of flying past it. The low values of 0.05 on 
X and Y position mean the controller is not too strict about the robot's exact final location — 
a small positional error is acceptable. The R matrix is set to diag([0.01, 0.01, 0.1]). The 
higher value of 0.1 on yaw torque compared to 0.01 on translational thrust tells the optimizer 
that rotating the robot costs more fuel than moving it in a straight line, so it avoids large 
sudden spin commands and prefers smaller, steady corrections instead. 

3.2 Optimal Gain Matrix Computation: 

Using MATLAB's built-in lqr() function, we solve the Algebraic Riccati Equation (ARE) 
and get  the optimal gain matrix K:   
K = lqr(A, B, Q, R); 

The result is a 3×6 gain matrix K. Each row of K corresponds to one control output (F_x, 
F_y,T_z), and each column corresponds to one state variable. This matrix encodes how 
strongly each state error should influence each control output. 

3.3 Reference Setpoint and Error Computation 
The desired final state (position, orientation, and zero velocity) is defined as the reference 
vector: 
% Example setpoint 
wr = [8; -8; pi + 0.99*pi; 0; 0; 0]; 
 
At every simulation timestep, the Transform Sensor measures the current state X, and the 
error is computed as: 
e = X_ref − X 

This error vector is then multiplied by the gain matrix K to generate the commanded 
generalized forces: 
U = K · e  =  [F_x;  F_y;  T_z] 


4. Thruster Allocation and Control Mapping 
The LQR outputs generalized forces [F_x, F_y, T_z] — idealized forces and torques at the 
robot's center of mass. However, the physical system uses four individual thrusters mounted 
on the chassis faces. So an allocation step is needed to translate the generalized commands 
into individual thruster commands. 
 
4.1 Thruster Geometry 
We have placed the Four thrusters  on each side of the square chassis at offset positions from 
the face centre. Their positions and thrust directions are encoded in: 
 
% Normal directions  
normals = [1,  0,  0; % Thruster 1: +X fac
          0,  1,  0;  % Thruster 2: +Y face 
        -1,  0,  0;   % Thruster 3: -X face 
         0, -1,  0]'  % Thruster 4: -Y face 
         
% Thruster moment arms  from body center  

r = [-0.2,  0.1,  0; 
   0.1, -0.2,  0; 
   0.2, -0.1,  0; 
 -0.1,  0.2,  0]' 
                                                                      
By using  moment arm offsets  we ensure that firing a thruster not only translates the body 
but also applies a torque proportional to the cross-product of its position vector and thrust 
direction. Placing thrusters away from the center of mass gives more rotational leverage, 
making yaw control more efficient. 

4.2 Forward Thruster Matrix  
The mapping between individual thruster forces [u1, u2, u3, u4] and generalized outputs 
[F_x, F_y, T_z] is done by the forward thruster matrix: 
 
B_thruster = [1,   0,  -1,   0;    % X-force  
               0,   1,   0,  -1;    % Y-force 
              -0.1, 0.1,-0.1, 0.1]; % Torque 
 
4.3 Rotation-Aware Allocation  
As the robot’s chassis rotates at every time step, the thrusters point in different world-frame 
directions depending on the current yaw angle θ. So we multiply a rotation matrix R(θ) to 
transform the body-frame thruster directions into world-frame equivalents: 
R_rot = [cos(θ), -sin(θ), 0; 
sin(θ),  cos(θ), 0; 
0, 0, 1]; 

Then the control allocation mapping matrix G which maps the generalized forces to four 
thruster forces is then computed as the Moore-Penrose pseudoinverse of R(θ) × B_thruster. 
G = pinv(R_rot * B_thruster); 

u = G * F;    % u = [u1; u2; u3; u4]  

This pseudoinverse approach is good: even if the system is over-actuated, it automatically 
distributes the forces in the most fuel-efficient way, using the minimum total thrust to achieve 
the commanded force. 

5. Closed-Loop Signal Flow 
The complete closed-loop control system can be understood as a data pipeline with four 
stages: 
1. Sense - The Transform Sensor measures the robot's current state X = [x, y, θ, ẋ, ẏ, θ̇ ] 
and converts physical signals to Simulink signals using PS-Simulink Converters. A 
Mux block assembles the individual signals into the state vector. 
2. Compare - The error e = Xref –X is computed by subtracting the measured state from 
the reference setpoint. This error vector tells how far the robot is from its goal in all 
six dimensions simultaneously. 
3. Control - Then the pre-computed K matrix is multiplied with  the error to yield the 
generalized force command U = [ Fx; Fy; Tz ]. This is the heart of the LQR: it decides 
how hard and in what direction to push. 
4. Actuate -  Then  MATLAB Function block applies the thruster allocation logic to 
convert [ Fx; Fy; Tz ] into [ u1; u2; u3; u4 ]. Simulink-PS Converters transform these 
back into physical signals, which are then fed into the External Force and Torque 
blocks on each chassis face.


6. Simulation Workflow: 
6.1. Workspace  
Initially we start by creating a fixed central point called the World Frame and joining it with a 
solver configuration. This acts as the absolute origin for the simulation. At this origin we 
create three  flat, thin boxes to act as walls using Brick Solid block in simscape multibody. 
These walls act as coordinate planes helping us see the space in 3D and track where the robot 
is moving: 
● X-Y Plane: Acts as the floor. 
● Y-Z Plane: Acts as the back wall. 
● X-Z Plane: Acts as the side wall. 
To make them easy to see in the 3D viewer, we give each                                                            
wall a different color and push them back slightly from                                                              
center so they form a corner box.                                                                      
6.2.Robot's Body
   
Next, we add another  solid brick block at the origin which will represent our Robot’s main 
body. Because this robot is in space, we manipulate physics to create a space-like 
environment.

● Turn Off Gravity: we add a mechanism Configuration block                                   
and set the gravity to zero inside it . we change the gravity to                                   
zero. This means things will only move when pushed by a                                     
motor or a thruster. 
● Let it Float Freely: Instead of welding the robot body to the             
                          
floor, We connect it to the World Frame using a 6-DOF (Degrees ofFreedom) Joint. 
This acts like an invisible string that allows the robot body to float, slide, and spin 
completely freely in any direction exactly like a real satellite in space. 

6.3. Thruster Locations  
To control how the robot moves (translation) and spins (orientation) in zero gravity, we place 
virtual thrusters on the main body using External Force and Torque block. To do this we 
create local reference frames on the faces of the chassis and apply forces using the External 
Force and Torque block. 

6.3.1 Locating the Control Frames 
1. Find the Face Centers: Inside the robot solid block, we create local coordinate frames 
at the exact center (centroid) of the robot body's side faces.. 
2. Shift to the desired point:Using Rigid Transform blocks,we slide these frames to the 
desired point and set the orientation such that the +z axis is pointing inwards on all 
the faces.  Placing thrusters away from the center gives the robot advantage, making it 
easier to rotate the chassis. 
 
6.3.2 Applying Forces and Torques 
After the frames are correctly placed and oriented on the chassis: 
1. We attach an External Force and Torque block to each thruster frame. 
2. This block acts asThruster. It takes a control signal from your MATLAB/Simulink 
code (e.g., "Fire Thruster 1 with 5 Newtons of force") and applies that vector directly 
to the frame, moving or spinning the floating robot base.

6.4  Closed-Loop Feedback Control System 
Next, to precisely control the robot's position and orientation, we use a closed-loop control 
system using a Linear Quadratic Regulator (LQR). The control workflow is as follows: 

6.4.1 State Feedback and Signal Conversion 
To get feedback we use a Transform Sensor block between the World Frame and the Robot 
Chassis. This sensor measures the robot's current states: 
● Linear position and velocity along the axes (x, y, x_dot, y_dot) 
● Angular position and velocity about the vertical axis (theta, theta_dot) 
This block outputs  physical signals which are converted into Simulink signals using 
PS-Simulink Converter blocks.Then we feed these individual signals into a Mux 
block to concatenate them into a single state vector. Here the order in which we feed 
the signal to mux block matters.                                                                                                                
X = [x; y; theta; x_dot; y_dot; theta_dot] 

6.4.2 Error Calculation: 
Next, we define a Reference Vector X_ref which contains our desired target location and 
orientation. To give the reference vector in simscape we use constant block and set the  
constant to the X_ref variable which we define in our matlab script. We subtract the measured 
state vector from this reference vector to calculate the system error: 
Error = X_ref - X 
Then we feed this  error vector into a Matrix Gain block. The optimal feedback gain matrix 
(K) is pre-calculated in MATLAB using the lqr function, which balances between fast 
response times with minimal fuel consumption and target location accuracy. Multiplying the 
error by this gain matrix yields our commanded generalized control forces and torques: 
U = [F_x; F_y; T_z]

6.4.3 Thruster Mapping: 
Now that our physical system uses individual thrusters on the chassis faces rather than an 
idealized force creator at the center of mass, we have to map these generalized forces to 
specific thruster outputs: 
1. The vector [F_x; F_y; T_z] is sent into a MATLAB Function block which contains 
our control allocation logic (thruster mapping matrix [u1; u2; u3; u4] ). This block 
calculates exactly how much thrust force each individual engine needs to produce. 
2. After that these numerical thrust commands are converted back into physical signals 
using Simulink-PS Converter blocks. 
3. Finally, these signals are fed into the External Force and Torque blocks located on the 
respective faces of the robot chassis, completing the closed control loop.


