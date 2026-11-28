ArmGeometry

%% planarIK tests

% Use a copy of link_list with unequal lengths so a2/d2 mix-ups can't hide
tl = link_list;
tl(2).a = 0.30;  tl(2).d = 0.10;  tl(3).a = 0.25;  tl(4).a = 0.15;
tol = 1e-9;

q = [0.4; 0; -0.6; 0.3]; % joint 2 is the fixed bend (ignored)
H = dhFwdKine(tl, q);
P = [H(1,4); H(2,4); q(1) + q(3) + q(4)];

% Test 1: both IK branches should reproduce the full target pose
[t1, t3, t4, ok] = planarIK(tl, P);
assert(ok, 'Test 1: reachable target reported unreachable')
for k = 1:2
    Hk = dhFwdKine(tl, [t1(k); 0; t3(k); t4(k)]);
    assert(norm(Hk - H, 'fro') < tol, 'Test 1: branch %d misses the target', k)
end
disp('Test 1 passed: both branches reach the target pose')

% Test 2: passing th_last should return the original branch exactly
[t1, t3, t4] = planarIK(tl, P, q);
assert(norm([t1; t3; t4] - q([1 3 4])) < tol, 'Test 2: wrong branch selected')
disp('Test 2 passed: th_last selects the matching branch')

% Test 3: a target far outside the workspace should be flagged
[~, ~, ~, ok] = planarIK(tl, [10; 10; 0]);
assert(~ok, 'Test 3: unreachable target reported reachable')
disp('Test 3 passed: unreachable target flagged')