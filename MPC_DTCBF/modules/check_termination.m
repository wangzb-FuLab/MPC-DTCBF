function stop = check_termination(dynamic_goal, k, params)
    stop = false;
    if norm(dynamic_goal.vel) < 0.2
        fprintf('捕获成功! 耗时 %.1f秒\n', k*params.dt);
        stop = true;
        return
    end
    
    % 最终目标逃逸检测
    if norm(dynamic_goal.pos - params.goal_points(end,:)) < 1.0
        fprintf('目标逃逸!\n');
        stop = true;
    end
end
