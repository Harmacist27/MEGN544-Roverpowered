% constAccelInterp: Provides the position p, velocity v, and acceleration a
% at a time t for a trajectory interpolated using the constant acceleration
% approach. Each of these are length M vectors.
%
% [p, v, a] = constAccelInterp(t, trajectory, transPercent)
% 
% p = position vector of length M
% v = velocity vector of length M
% a = acceleration vector of length M
%
% t = time of interest. If t is before or after the trajectory the function
% returns the same value as the initial or final time would, respectively.
% trajectory = N x (M + 1) array of points. There are N waypoints in the
% trajectory and the remaining M columns are the point to be reached at
% that time
% transPercent = percentage of the trajectory time to use for the constant
% acceleration transition. This must be in the range [0, 0.5]. It is to be
% taken relative to the shorter duration segment when interpolating between
% two linear segments.
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/9/2026

function [p, v, a] = constAccelInterp(t, trajectory, transPercent)

% unpack trajectory
tk = trajectory(:,1);
qk = trajectory(:,2:end);

N = length(tk);
M = size(qk, 2);
p = qk(1,:);  v = zeros(1, M);  a = zeros(1, M);

% handle out-of-range times
if t <= tk(1) % before start time
    p = qk(1,:);
    v = zeros(size(qk(1,:)));
    a = zeros(size(qk(1,:)));
    return
elseif t >= tk(N) % after end time
    p = qk(N,:);
    v = zeros(size(qk(1,:)));
    a = zeros(size(qk(1,:)));
    return
end

% precompute segment quantities 
Tk = zeros(N-1, 1);
for k = 1:N-1
    Tk(k) = tk(k+1) - tk(k);
end

% blend duration
tb = zeros(N,1); % blend time
tb(1) = transPercent * Tk(1); % start time
tb(N) = transPercent * Tk(N-1); % end time
for k = 2:N-1
    tb(k) = transPercent * min(Tk(k-1), Tk(k));
end

vlin = zeros(N-1, size(qk,2));
for k = 1:N-1
    Teff = Tk(k);
    if k == 1
        Teff = Teff - tb(1)/2;
    end
    if k == N-1
        Teff = Teff - tb(N)/2;
    end
    vlin(k,:) = (qk(k+1,:) - qk(k,:)) / Teff;
end

% compute blend acceleration at each waypoint
ablend = zeros(N, size(qk,2)); % constant blend acceleration
ablend(1,:) =  vlin(1,:) / tb(1); % start blend acceleration
ablend(N,:) = -vlin(N-1,:) / tb(N); % end blend acceleration
for k = 2:N-1
    ablend(k,:) = (vlin(k,:) - vlin(k-1,:)) / (2*tb(k)); 
end

v_in = zeros(1, size(qk,2));

% where does t land?
for k = 1:N % inside blend region around waypoint
    if k == 1
        inBlend = (t <= tk(1) + tb(1)); % one-sided, forward only
        tau = t - tk(1); % ranges [0, tb(1)]
        v_in = 0;
    elseif k == N
        inBlend = (t >= tk(N) - tb(N)); % one-sided, backward only
        tau = t - tk(N);
        v_in = 0;
    else
        inBlend = (abs(t - tk(k)) <= tb(k)); % centered at tk(k)
        tau = t - tk(k);
        v_in = (vlin(k-1,:) + vlin(k,:)) / 2;
    end

    if inBlend
        if k == 1 || k == N
            c = 0; % one-sided blend: starts/ends at rest exactly on the waypoint
        else
            c = tb(k)^2; % centered blend
        end
        p = qk(k,:) + v_in*tau + 0.5*ablend(k,:)*(tau^2 + c);
        v = v_in + ablend(k,:)*tau;
        a = ablend(k,:);
        return
    end
end

for k = 1:N-1 % linear region
    if k == 1
        startWidth = tb(1); % one-sided blend, full width
    else
        startWidth = tb(k); % centered blend, half width
    end
    if k+1 == N
        endWidth = tb(N); % one-sided blend, full width
    else
        endWidth = tb(k+1); % centered blend, half width
    end

    if t > tk(k) + startWidth && t < tk(k+1) - endWidth
        shift = 0;
        if k == 1
            shift = tb(1)/2;
        end
        p = qk(k,:) + vlin(k,:)*(t-tk(k) - shift);
        v = vlin(k,:);
        a = zeros(1, size(qk,2));
        return
    end
end
end