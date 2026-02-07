function dynamic_goal = update_goal(dynamic_goal, goal_points, obs_pos_goal, obs_radius_goal, vel_goal, params)
    current_goal = goal_points(dynamic_goal.current_goal,:);
    k_att = 9;
    k_rep = 8;
    d_safe = 2.5;
    m = params.m;
    g = params.g;

    if norm(dynamic_goal.pos - current_goal) < 1.0
        if dynamic_goal.current_goal < size(goal_points,1)
            dynamic_goal.current_goal = dynamic_goal.current_goal + 1;
            current_goal = goal_points(dynamic_goal.current_goal,:);
        end
    end

    if norm(dynamic_goal.pos - current_goal) > 1
        [F_att, F_rep] = compute_forces(dynamic_goal.pos, current_goal, obs_pos_goal, obs_radius_goal, k_att, k_rep, d_safe);
        F_total = F_att + F_rep;

        acc_goal = [F_total(1)/m, F_total(2)/m, F_total(3)/m - g];
        vel_goal = vel_goal + acc_goal * params.dt;
        for i = 1:3
            if vel_goal(i) > 3
                vel_goal(i) = 3;
            end
        end
        dynamic_goal.vel = vel_goal;
        fprintf('目标速度%.1f\n',sqrt(vel_goal(1)^2+vel_goal(2)^2+vel_goal(3)^2))
        dynamic_goal.pos = dynamic_goal.pos + vel_goal * params.dt + 0.5 * acc_goal * params.dt^2;
    end
end

function [F_att, F_rep] = compute_forces(pos, goal, obstacles, obs_radius, k_att, k_rep, d_safe)
    d_goal = norm(pos - goal);
    F_att = -k_att * (pos - goal) / d_goal;

    F_rep = [0, 0, 0];
    for i = 1:size(obstacles, 1)
        obs_pos = obstacles(i, 1:3);
        radius = obs_radius(i);
        d_obs = norm(pos - obs_pos) - radius - 0.2;
        if d_obs < d_safe
            dir_rep = (pos - obs_pos) / norm(pos - obs_pos);
            F_rep = F_rep + k_rep * (1/d_obs - 1/d_safe) * (1/d_obs^2) * dir_rep;
        end
    end
end
