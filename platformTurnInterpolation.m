function [q, t1] = platformTurnInterpolation(...
    phi_d, phi_0, alpha_0, t0, t, q0, b_rover, r_w)

    % Initialize q vector
    q = zeros(7,1);

    % x and y should be the same as previous state
    q(6) = q0(6);
    q(7) = q0(7);

    % Calculate change in angle
    dphi = atan2(sin(phi_d - phi_0), cos(phi_d-phi_0));
    phi_d = phi_0 + dphi;
    
    % Calculate acceleration
    alpha = alpha_0*sign(dphi);

    % Calculate time of switch between acceleration and deceleration
    ts = t0 + sqrt(abs(dphi)/alpha_0);

    % Calculate end of turn time
    t1 = t0 + 2*sqrt(abs(dphi)/alpha_0);

    % If time is before turn
    if t < t0
        phi = phi_0;
        phi_dot = 0;
    
    % If time is during acceleration
    elseif t < ts
        phi_dot = alpha*(t-t0);
        phi = phi_0 + (alpha/2)*(t-t0)^2;
    
    % If time is during deceleration
    elseif t < t1
        phi_dot = alpha*(t1-t);
        phi = phi_d - (alpha/2)*(t1-t)^2;

    % If time is post tern
    else 
        phi_dot = 0;
        phi = phi_d;
    end
    
    % Calculate wheel kinematics
    theta_dot_r = b_rover*phi_dot/(2*r_w);
    theta_dot_l = -theta_dot_r;

    % Assign states
    q(1) = theta_dot_l;
    q(3) = theta_dot_r;
    q(5) = phi;
end