addpath(fullfile(fileparts(mfilename('fullpath')), 'jack_PA_functions'));

%% Define the arm's links

rho_pla = 1240; % kg/m^3, density of PLA
t = 0.003; % m, thickness of 3D printed walls

%% Link 1, shoulder hub, no length
a1 = 0;
d1 = 0;
al1 = -pi/2;
th1 = [];
os1 = 0; % TODO: Replace with real value

% link 1 mass, not a moving link so pretty simple
com1 = zeros(3,1); % a=d=0, just a hub on joint 1.
mass1 = 0.02; % kg, small estimate
inertia1 = 1e-6*eye(3); % teeny-tiny inertia

link_list(1) = createLink(a1, d1, al1, th1, os1, com1, mass1, inertia1);

%% Link 2, upper arm, shoulder pivot -> elbow bearing
b2 = 0.035; % m, linkage 2 cross-sectional side length
bi2 = b2 - 2*t; % m, linkage 2 inner cross-sectional side length

a2 = .25; % m, estimate of 25 cm
d2 = .03; % m, estimate of 3 cm
al2 = -al1; % intentionally tied to al1, simplifies dynamics and is a reasonable assumption
th2 = 0;
os2 = 0; % TODO: Replace with real value

% link 2 section A mass
com2A = [-a2/2; 0; 0];
mass2A = rho_pla * (b2^2 - bi2^2) * a2; % kg
inertia2A = diag([...
    mass2A*(b2^2 + bi2^2)/6, ...
    mass2A*(a2^2 + b2^2 + bi2^2)/12, ...
    mass2A*(a2^2 + b2^2 + bi2^2)/12]);

% link 2 section B mass
com2B = [-a2; -d2/2; 0];
mass2B = rho_pla * (b2^2 - bi2^2) * d2; % kg
inertia2B = diag([...
    mass2B*(d2^2 + b2^2 + bi2^2)/12, ...
    mass2B*(b2^2 + bi2^2)/6, ...
    mass2B*(d2^2 + b2^2 + bi2^2)/12]);

% link 2 motor
com2M = [0; 0; 0];
mass2M = 0.055; % kg, mass of MG996R-class servo
inertia2M = zeros(3); % treat motor as point mass

% link 2 combine!
com2List = [com2A, com2B, com2M];
mass2List = [mass2A, mass2B, mass2M];
inertia2List = cat(3, inertia2A, inertia2B, inertia2M);

[mass2, com2, inertia2] = combineBodies(mass2List, com2List, inertia2List);

link_list(2) = createLink(a2, d2, al2, th2, os2, com2, mass2, inertia2);

%% Link 3, forearm, elbow -> wrist pivot
b3 = 0.025; % m, linkage 3 cross-sectional side length
bi3 = b3 - 2*t; % m, linkage 3 inner cross-sectional side length

a3 = .075; % m, estimate of 7.5 cm
d3 = 0;
al3 = 0;
th3 = [];
os3 = 0; % TODO: Replace with real value

com3A = [-a3/2; 0; 0]; % rod along x3
mass3A = rho_pla * (b3^2 - bi3^2) * (a3);
inertia3A = diag([...
    mass3A*(b3^2 + bi3^2)/6, ...
    mass3A*(a3^2 + b3^2 + bi3^2)/12, ...
    mass3A*(a3^2 + b3^2 + bi3^2)/12]);

% link 3 motor
com3M = [0; 0; 0];
mass3M = 0.0134; % kg, mass of MG90S-class servo
inertia3M = zeros(3); % treat motor as point mass 

% link 3 combine!
com3List = [com3A, com3M];
mass3List = [mass3A, mass3M];
inertia3List = cat(3, inertia3A, inertia3M);

[mass3, com3, inertia3] = combineBodies(mass3List, com3List, inertia3List);


link_list(3) = createLink(a3, d3, al3, th3, os3, com3, mass3, inertia3);

%% Link 4, gripper, wrist -> fingertip
b4 = 0.015; % m, linkage 4 cross-sectional side length
bi4 = b4 - 2*t; % m, linkage 4 inner cross-sectional side length

a4 = .15; % TODO: Replace with real value
d4 = 0;
al4 = 0;
th4 = [];
os4 = 0; % TODO: Replace with real value


com4A = [-a4/2; 0; 0]; % rod along x4
mass4A = rho_pla * (b4^2 - bi4^2) * (a4);
inertia4A = diag([...
    mass4A*(b4^2 + bi4^2)/6, ...
    mass4A*(a4^2 + b4^2 + bi4^2)/12, ...
    mass4A*(a4^2 + b4^2 + bi4^2)/12]);

% link 4 motor
com4M = [-0.10; 0; 0];
mass4M = 0.0134; % kg, mass of MG90S-class servo
inertia4M = zeros(3); % treat motor as point mass 

% link 4 combine!
com4List = [com4A, com4M];
mass4List = [mass4A, mass4M];
inertia4List = cat(3, inertia4A, inertia4M);

[mass4, com4, inertia4] = combineBodies(mass4List, com4List, inertia4List);

link_list(4) = createLink(a4, d4, al4, th4, os4, com4, mass4, inertia4);

%% Forward Kinematics Check
% zero-angle config, should be at (0.475; 0.03; 0)
q = zeros(3,1); 
za = dhFwdKine(link_list, q);

% fill empty angles with NaN to appease our Simulink overlords
for i = 1:numel(link_list)
    if isempty(link_list(i).theta) == true
        link_list(i).theta = NaN;
    end
end

%out = sim("ArmSubsystemTest")

%% CombineBodies helper
function [m, com, I] = combineBodies(mList, comList, IList)

m = sum(mList);
com = comList*mList' / m;
I = zeros(3);

for i = 1:numel(mList)
    s = comList(:,i) - com;
    I = I + IList(:,:,i) + mList(i)*((s'*s)*eye(3) - s*s');
end

end