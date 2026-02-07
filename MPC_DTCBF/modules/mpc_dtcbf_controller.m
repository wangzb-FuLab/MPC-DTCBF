function [u, feasible] = mpc_dtcbf_controller(pos, vel, goal_pos, obs_pos, obs_radius, params, target_history, current_time_step, current_goal_pos)
    options = optimoptions('fmincon',...
        'Algorithm','sqp',...
        'Display','off',...
        'MaxIterations',1000);

    u0 = [0; 0; params.m*params.g];

    lb = [-2.5; -2.5; 0];
    ub = [0.8; 0.8; params.T_max];

    try
        u = fmincon(@(u)cost_function(u, pos, vel, goal_pos, params.N, params.Q, params.dt, params.m, params.g),...
                   u0,...
                   [], [], [], [], lb, ub,...
                   @(u)constraints(u, pos, vel, obs_pos, obs_radius,...
                                  params.N, params.safety_margin, params.alpha, params.dt, params.m, params.g, params.max_angle, params,...
                                  target_history, current_time_step, current_goal_pos),...
                   options);
        feasible = true;
    catch
        u = u0;
        feasible = false;
    end
end

function cost = cost_function(u, pos, vel, goal, N, Q, dt, m, g)
    cost = 0;
    x = [pos, vel];
    for k = 1:N
        x = dynamics_model(x, u, dt, m, g);
        cost = cost + (x(1:3)-goal)*Q*(x(1:3)-goal)';
    end
end

function [c, ceq] = constraints(u, pos, vel, obs_pos, obs_radius,...
                                N, safety_margin, alpha, dt, m, g, max_angle, params,...
                                target_history, current_time_step, current_goal_pos)
    c = [];
    ceq = [];
    x = [pos, vel];
    x_next = dynamics_model(x, u, dt, m, g);

    max_position_change = calculate_max_position_change(target_history, current_time_step);
    if size(target_history, 1) >= 2
        estimated_vel = (current_goal_pos - target_history(end-1,:)) / dt;
    else
        estimated_vel = [0, 0, 0];
    end

    for k = 1:N
        x_next = dynamics_model(x_next, u, dt, m, g);
        vel_all = norm(x_next(4:6));

        c = [c; vel_all-5];
        horiz_acc = norm(u(1:2));
        tilt_limit = (u(3)/m + g)*tan(max_angle);
        c = [c; horiz_acc - tilt_limit];

        predicted_goal_pos = current_goal_pos + k * dt * estimated_vel;
        position_change = norm(predicted_goal_pos - current_goal_pos);
        if max_position_change > 0
            G_value = g_function(position_change / max_position_change);
        else
            G_value = 0;
        end

        for i = 1:size(obs_pos,1)
            h_current = norm(x(1:3) - obs_pos(i,:)) - obs_radius(i) - safety_margin;
            h_next = norm(x_next(1:3) - obs_pos(i,:)) - obs_radius(i) - safety_margin;
            delta_h = h_next - h_current;

            l_kj = norm(x(1:3) - obs_pos(i,:)) - obs_radius(i);
            gamma_val = calculate_gamma(l_kj, params);

            cbf_constraint = delta_h + G_value - gamma_val * h_current;
            c = [c; -cbf_constraint];
        end
    end
end

function x_next = dynamics_model(x, u, dt, m, g)
    pos = x(1:3);
    vel = x(4:6);
    acc = [u(1)/m, u(2)/m, u(3)/m - g];
    vel_next = vel + acc*dt;
    pos_next = pos + vel*dt + 0.5*acc*dt^2;
    x_next = [pos_next, vel_next];
end

function max_change = calculate_max_position_change(target_history, current_time_step)
    max_change = 0;
    history_length = min(current_time_step, size(target_history, 1));

    if history_length > 1
        for i = 1:history_length-1
            change = norm(target_history(i+1, :) - target_history(i, :));
            if change > max_change
                max_change = change;
            end
        end
    end
end

function G = g_function(ratio)
    ratio = max(0, min(1, ratio));
    G = ratio;
end

function gamma_val = calculate_gamma(l_kj, params)
    A = params.gamma_A;
    c_param = params.gamma_c;
    l_E = params.gamma_l_E;
    gamma_val = A * (1 + erf(c_param * (l_kj - l_E)));
    gamma_val = max(0, gamma_val);
end
