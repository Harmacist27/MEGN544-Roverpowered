addpath('jack_PA_functions');

%% Define the arm's links
% Link 1
a1 = 0;
d1 = 0;
al1 = -pi/2;
th1 = [];
os1 = 0; % TODO: Replace with real value
com1 = zeros(3,1); % TODO: Replace with real value
mass1 = 1; % TODO: Replace with real value
inertia1 = eye(3); % TODO: Replace with real value

link_list(1) = createLink(a1, d1, al1, th1, os1, com1, mass1, inertia1);

% Link 2
a2 = .3; % TODO: Replace with real value
d2 = .1; % TODO: Replace with real value
al2 = -al1; % intentionally tied to al1, simplifies dynamics
th2 = 0;
os2 = 0; % TODO: Replace with real value
com2 = zeros(3,1); % TODO: Replace with real value
mass2 = 1; % TODO: Replace with real value
inertia2 = eye(3); % TODO: Replace with real value

link_list(2) = createLink(a2, d2, al2, th2, os2, com2, mass2, inertia2);

% Link 3
a3 = .25; % TODO: Replace with real value
d3 = 0;
al3 = 0;
th3 = [];
os3 = 0; % TODO: Replace with real value
com3 = zeros(3,1); % TODO: Replace with real value
mass3 = 1; % TODO: Replace with real value
inertia3 = eye(3); % TODO: Replace with real value

link_list(3) = createLink(a3, d3, al3, th3, os3, com3, mass3, inertia3);

% Link 4
a4 = .15; % TODO: Replace with real value
d4 = 0;
al4 = 0;
th4 = [];
os4 = 0; % TODO: Replace with real value
com4 = zeros(3,1); % TODO: Replace with real value
mass4 = 1; % TODO: Replace with real value
inertia4 = eye(3); % TODO: Replace with real value

%% Forward Kinematics Check
link_list(4) = createLink(a4, d4, al4, th4, os4, com4, mass4, inertia4);

% zero-angle config, should be at (3, 1)
% q = zeros(4,1); 
% za = dhFwdKine(link_list, q);

% fill empty angles with NaN to appease our Simulink overlords
for i = 1:numel(link_list)
    if isempty(link_list(i).theta) == true
        link_list(i).theta = NaN;
    end
end

out = sim("ArmSubsystemTest")