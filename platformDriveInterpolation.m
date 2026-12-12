function [q, t2] = platformDriveInterpolation(...
    x0, y0, xd, yd, v_max, a_0, t0, t, q_0, r_w)
    
    % Initialize q vector
    q = zeros(7,1);

    % Heading remains the same
    phi = q_0(5);
    q(5) = phi;

    % Calculate total distance to travel
    d_t = norm([xd-x0,yd-y0]);

    % No distance case
    if d_t == 0
        q(6) = xd;
        q(7) = yd;
        t2 = t0;
        return
    end

    % Handle abridged velocity section
    v_p = min(v_max, sqrt(a_0*d_t));

    % Calculate transition times
    tA = t0 + v_p/a_0;
    tB = t0 + d_t/v_p;
    t2 = t0 + d_t/v_p + v_p/a_0;

    % If time is before start
    if t < t0
        d = 0;
        v = 0;
    
    % Acceleration phase
    elseif t < tA
        d = (a_0/2)*(t-t0)^2;
        v = a_0*(t-t0);
      
    % Constant velocity phase
    elseif t < tB
        d = (v_p^2/(2*a_0))+v_p*(t-tA);
        v = v_p;

    % Deceleration phase
    elseif t < t2
        d = d_t - (a_0/2)*(t2-t)^2;
        v = a_0*(t2-t);

    % If time is after arrival
    else
        d = d_t;
        v = 0;
    end

    % Calculate variables
    x = x0 + d*cos(phi);
    y = y0 + d*sin(phi);
    x_dot = v*cos(phi);
    y_dot = v*sin(phi);

    theta_dot = v/r_w;

    % Fill state vector
    q(1) = theta_dot;
    q(3) = theta_dot;
    q(6) = x;
    % q(7) = x_dot;
    q(7) = y;
    % q(9) = y_dot;
end