addpath('jack_PA_functions');

%% Define the arm's links

rho_pla = 1240; % kg/m^3, density of PLA
t = 0.003; % m, thickness of 3D printed walls

% Link 1, shoulder hub, no length
a1 = 0;
d1 = 0;
al1 = -pi/2;
th1 = [];
os1 = 0; % TODO: Replace with real value
com1 = zeros(3,1); % a=d=0, just a hub on joint 1.
mass1 = 0.02; % kg, small estimate
inertia1 = 1e-6*eye(3); % teeny-tiny inertia

link_list(1) = createLink(a1, d1, al1, th1, os1, com1, mass1, inertia1);

% Link 2, upper arm, shoulder pivot -> elbow bearing
b2 = 0.035; % m, linkage 2 cross-sectional side length
bi2 = b2 - 2*t; % m, linkage 2 inner cross-sectional side length

a2 = .25; % m, estimate of 25 cm
d2 = .03; % m, estimate of 3 cm
al2 = -al1; % intentionally tied to al1, simplifies dynamics and is a reasonable assumption
th2 = 0;
os2 = 0; % TODO: Replace with real value

% link 2 part A
com2A = [-a2/2; 0; 0];
mass2A = rho_pla * (b2^2 - bi2^2) * a2; % kg
inertia2A = diag([mass2A*(b2^2 + bi2^2)/6, ...
    mass2A*(a2^2 + b2^2 + bi2^2)/12, ...
    mass2A*(a2^2 + b2^2 + bi2^2)/12]);

% link 2 part B
com2B = [-a2; -d2/2; 0];
mass2B = rho_pla * (b2^2 - bi2^2) * d2; % kg
inertia2B = diag([mass2B*(d2^2 + b2^2 + bi2^2)/12, ...
    mass2B*(b2^2 + bi2^2)/6, ...
    mass2B*(d2^2 + b2^2 + bi2^2)/12]);

% link 2 combine!
com2 = (com2A*mass2A + com2B*mass2B)/(mass2A + mass2B); % mass-weighted
mass2 = mass2A + mass2B; % kg

sA = com2A - com2;
sB = com2B - com2;

inertia2 = inertia2A + mass2A*((sA'*sA)*eye(3) - sA*sA') + ...
    inertia2B + mass2B*((sB'*sB)*eye(3) - sB*sB');

link_list(2) = createLink(a2, d2, al2, th2, os2, com2, mass2, inertia2);

% Link 3, forearm, elbow -> wrist pivot
b3 = 0.025; % m, linkage 3 cross-sectional side length
bi3 = b3 - 2*t; % m, linkage 3 inner cross-sectional side length

a3 = .075; % m, estimate of 7.5 cm
d3 = 0;
al3 = 0;
th3 = [];
os3 = 0; % TODO: Replace with real value
com3 = [-a3/2; 0; 0]; % rod along x3
mass3 = rho_pla * (b3^2 - bi3^2) * (a3);
inertia3 = diag([mass3*(b3^2 + bi3^2)/6, ...
    mass3*(a3^2 + b3^2 + bi3^2)/12, ...
    mass3*(a3^2 + b3^2 + bi3^2)/12]);

link_list(3) = createLink(a3, d3, al3, th3, os3, com3, mass3, inertia3);

% Link 4, gripper, wrist -> fingertip
b4 = 0.015; % m, linkage 4 cross-sectional side length
bi4 = b4 - 2*t; % m, linkage 4 inner cross-sectional side length

a4 = .15; % TODO: Replace with real value
d4 = 0;
al4 = 0;
th4 = [];
os4 = 0; % TODO: Replace with real value
com4 = [-a4/2; 0; 0]; % rod along x4
mass4 = rho_pla * (b4^2 - bi4^2) * (a4);
inertia4 = diag([mass4*(b4^2 + bi4^2)/6, ...
    mass4*(a4^2 + b4^2 + bi4^2)/12, ...
    mass4*(a4^2 + b4^2 + bi4^2)/12]);

%% Forward Kinematics Check
link_list(4) = createLink(a4, d4, al4, th4, os4, com4, mass4, inertia4);

% zero-angle config, should be at (0.475; 0.03; 0)
q = zeros(3,1); 
za = dhFwdKine(link_list, q)

% fill empty angles with NaN to appease our Simulink overlords
for i = 1:numel(link_list)
    if isempty(link_list(i).theta) == true
        link_list(i).theta = NaN;
    end
end

%out = sim("ArmSubsystemTest")