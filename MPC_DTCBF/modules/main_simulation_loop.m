function params = main_simulation_loop(params)
    % 初始化无人机状态
    pos1 = [10, 3, 3];
    pos2 = [14, 3, 3];
    pos3 = [18, 3, 3];
    pos4 = [10, 7, 3];
    pos5 = [14, 7, 3];
    pos6 = [18, 7, 3];
    pos7 = [22, 7, 3];
    pos8 = [22, 3, 3];
    vel1 = [0, 0, 0];
    vel2 = [0, 0, 0];
    vel3 = [0, 0, 0];
    vel4 = [0, 0, 0];
    vel5 = [0, 0, 0];
    vel6 = [0, 0, 0];
    vel7 = [0, 0, 0];
    vel8 = [0, 0, 0];

    % 初始化目标状态
    dynamic_goal = struct('pos',[20,20,5], 'vel',[0,0,0], 'current_goal',1);

    % 计算子目标点坐标
    X_goal = dynamic_goal.pos(1) + params.d*sin(params.theta).*cos(params.phi_angle);
    Y_goal = dynamic_goal.pos(2) + params.d*sin(params.theta).*sin(params.phi_angle);
    Z_goal = dynamic_goal.pos(3) + params.d*cos(params.theta);

    dynamic_goal.subTarget1 = [X_goal(1,1),Y_goal(1,1),Z_goal(1,1)];
    dynamic_goal.subTarget2 = [X_goal(1,2),Y_goal(1,2),Z_goal(1,2)];
    dynamic_goal.subTarget3 = [X_goal(1,3),Y_goal(1,3),Z_goal(1,3)];
    dynamic_goal.subTarget4 = [X_goal(1,4),Y_goal(1,4),Z_goal(1,4)];
    dynamic_goal.subTarget5 = [X_goal(1,5),Y_goal(1,5),Z_goal(1,5)];
    dynamic_goal.subTarget6 = [X_goal(1,6),Y_goal(1,6),Z_goal(1,6)];
    dynamic_goal.subTarget7 = [X_goal(1,7),Y_goal(1,7),Z_goal(1,7)];
    dynamic_goal.subTarget8 = [X_goal(1,8),Y_goal(1,8),Z_goal(1,8)];

    % 收集所有无人机当前位置和速度
    uav_positions = [pos1; pos2; pos3; pos4; pos5; pos6; pos7; pos8];
    uav_velocities = [vel1; vel2; vel3; vel4; vel5; vel6; vel7; vel8];
    sub_targets = [dynamic_goal.subTarget1;
                   dynamic_goal.subTarget2;
                   dynamic_goal.subTarget3;
                   dynamic_goal.subTarget4;
                   dynamic_goal.subTarget5;
                   dynamic_goal.subTarget6;
                   dynamic_goal.subTarget7;
                   dynamic_goal.subTarget8];

    % 使用拍卖算法分配目标点
    [assignments, ~] = auction_algorithm(uav_positions, uav_velocities, sub_targets);

    UVA_subTarget1 = sub_targets(assignments(1),:);
    UVA_subTarget2 = sub_targets(assignments(2),:);
    UVA_subTarget3 = sub_targets(assignments(3),:);
    UVA_subTarget4 = sub_targets(assignments(4),:);
    UVA_subTarget5 = sub_targets(assignments(5),:);
    UVA_subTarget6 = sub_targets(assignments(6),:);
    UVA_subTarget7 = sub_targets(assignments(7),:);
    UVA_subTarget8 = sub_targets(assignments(8),:);

    % 初始化数据存储矩阵
    data_matrix = zeros(length(params.t), 1+(params.M+1)*6);
    data_matrix(:,1) = params.t';

    % 创建列名
    column_names = {'Time'};
    for UVA_id = 1:params.M+1
        column_names = [column_names, ...
            sprintf('UVA%d_X', UVA_id),...
            sprintf('UVA%d_Y', UVA_id),...
            sprintf('UVA%d_Z', UVA_id),...
            sprintf('UVA%d_Xvel', UVA_id),...
            sprintf('UVA%d_Yvel', UVA_id),...
            sprintf('UVA%d_Zvel', UVA_id)];
    end

    target_history = [];
    for k = 1:length(params.t)
        % 在excel中写入数据
        data_matrix(k, 2:4) = dynamic_goal.pos;
        data_matrix(k, 5:7) = dynamic_goal.vel;
        data_matrix(k, 8:10) = pos1;
        data_matrix(k, 11:13) = vel1;
        data_matrix(k, 14:16) = pos2;
        data_matrix(k, 17:19) = vel2;
        data_matrix(k, 20:22) = pos3;
        data_matrix(k, 23:25) = vel3;
        data_matrix(k, 26:28) = pos4;
        data_matrix(k, 29:31) = vel4;
        data_matrix(k, 32:34) = pos5;
        data_matrix(k, 35:37) = vel5;
        data_matrix(k, 38:40) = pos6;
        data_matrix(k, 41:43) = vel6;
        data_matrix(k, 44:46) = pos7;
        data_matrix(k, 47:49) = vel7;
        data_matrix(k, 50:52) = pos8;
        data_matrix(k, 53:55) = vel8;

        % 构建包含其他无人机的障碍物列表
        obs_pos_u1 = [params.obs_pos; pos2; pos3; pos4; pos5; pos6; pos7; pos8; dynamic_goal.pos];
        obs_radius_u1 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u2 = [params.obs_pos; pos1; pos3; pos4; pos5; pos6; pos7; pos8; dynamic_goal.pos];
        obs_radius_u2 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u3 = [params.obs_pos; pos1; pos2; pos4; pos5; pos6; pos7; pos8; dynamic_goal.pos];
        obs_radius_u3 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u4 = [params.obs_pos; pos1; pos2; pos3; pos5; pos6; pos7; pos8; dynamic_goal.pos];
        obs_radius_u4 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u5 = [params.obs_pos; pos1; pos2; pos3; pos4; pos6; pos7; pos8; dynamic_goal.pos];
        obs_radius_u5 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u6 = [params.obs_pos; pos1; pos2; pos3; pos4; pos5; pos7; pos8; dynamic_goal.pos];
        obs_radius_u6 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u7 = [params.obs_pos; pos1; pos2; pos3; pos4; pos5; pos6; pos8; dynamic_goal.pos];
        obs_radius_u7 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_u8 = [params.obs_pos; pos1; pos2; pos3; pos4; pos5; pos6; pos7; dynamic_goal.pos];
        obs_radius_u8 = [params.obs_radius; repmat(params.UAV_radius,8,1)];
        obs_pos_goal = [params.obs_pos; pos1; pos2; pos3; pos4; pos5; pos6; pos7; pos8];
        obs_radius_goal = [params.obs_radius; repmat(params.UAV_radius,8,1)];

        target_history = [target_history; dynamic_goal.pos];

        % MPC-CBF控制器
        [u1, ~] = mpc_dtcbf_controller(pos1, vel1, UVA_subTarget1,...
            obs_pos_u1, obs_radius_u1, params, target_history, k, dynamic_goal.pos);
        [u2, ~] = mpc_dtcbf_controller(pos2, vel2, UVA_subTarget2,...
            obs_pos_u2, obs_radius_u2, params, target_history, k, dynamic_goal.pos);
        [u3, ~] = mpc_dtcbf_controller(pos3, vel3, UVA_subTarget3,...
            obs_pos_u3, obs_radius_u3, params, target_history, k, dynamic_goal.pos);
        [u4, ~] = mpc_dtcbf_controller(pos4, vel4, UVA_subTarget4,...
            obs_pos_u4, obs_radius_u4, params, target_history, k, dynamic_goal.pos);
        [u5, ~] = mpc_dtcbf_controller(pos5, vel5, UVA_subTarget5,...
            obs_pos_u5, obs_radius_u5, params, target_history, k, dynamic_goal.pos);
        [u6, ~] = mpc_dtcbf_controller(pos6, vel6, UVA_subTarget6,...
            obs_pos_u6, obs_radius_u6, params, target_history, k, dynamic_goal.pos);
        [u7, ~] = mpc_dtcbf_controller(pos7, vel7, UVA_subTarget7,...
            obs_pos_u7, obs_radius_u7, params, target_history, k, dynamic_goal.pos);
        [u8, ~] = mpc_dtcbf_controller(pos8, vel8, UVA_subTarget8,...
            obs_pos_u8, obs_radius_u8, params, target_history, k, dynamic_goal.pos);

        % 动力学更新
        [pos1, vel1] = update_dynamics(pos1, vel1, u1, params);
        [pos2, vel2] = update_dynamics(pos2, vel2, u2, params);
        [pos3, vel3] = update_dynamics(pos3, vel3, u3, params);
        [pos4, vel4] = update_dynamics(pos4, vel4, u4, params);
        [pos5, vel5] = update_dynamics(pos5, vel5, u5, params);
        [pos6, vel6] = update_dynamics(pos6, vel6, u6, params);
        [pos7, vel7] = update_dynamics(pos7, vel7, u7, params);
        [pos8, vel8] = update_dynamics(pos8, vel8, u8, params);

        dynamic_goal = update_goal(dynamic_goal, params.goal_points, obs_pos_goal, obs_radius_goal, params.vel_goal, params);
        params.d = 1.5 + 5*exp(-params.lambda * k);

        X_goal = dynamic_goal.pos(1) + params.d*sin(params.theta).*cos(params.phi_angle);
        Y_goal = dynamic_goal.pos(2) + params.d*sin(params.theta).*sin(params.phi_angle);
        Z_goal = dynamic_goal.pos(3) + params.d*cos(params.theta);

        dynamic_goal.pos1 = [X_goal(1,1),Y_goal(1,1),Z_goal(1,1)];
        dynamic_goal.pos2 = [X_goal(1,2),Y_goal(1,2),Z_goal(1,2)];
        dynamic_goal.pos3 = [X_goal(1,3),Y_goal(1,3),Z_goal(1,3)];
        dynamic_goal.pos4 = [X_goal(1,4),Y_goal(1,4),Z_goal(1,4)];
        dynamic_goal.pos5 = [X_goal(1,5),Y_goal(1,5),Z_goal(1,5)];
        dynamic_goal.pos6 = [X_goal(1,6),Y_goal(1,6),Z_goal(1,6)];
        dynamic_goal.pos7 = [X_goal(1,7),Y_goal(1,7),Z_goal(1,7)];
        dynamic_goal.pos8 = [X_goal(1,8),Y_goal(1,8),Z_goal(1,8)];

        UVA_subTarget1 = dynamic_goal.pos1;
        UVA_subTarget2 = dynamic_goal.pos2;
        UVA_subTarget3 = dynamic_goal.pos3;
        UVA_subTarget4 = dynamic_goal.pos4;
        UVA_subTarget5 = dynamic_goal.pos5;
        UVA_subTarget6 = dynamic_goal.pos6;
        UVA_subTarget7 = dynamic_goal.pos7;
        UVA_subTarget8 = dynamic_goal.pos8;

        % 可视化更新
        update_visualization(params.traj1,params.traj2,params.traj3,params.traj4,...
            params.traj5,params.traj6,params.traj7,params.traj8,...
            params.uav1,params.uav2,params.uav3,params.uav4,...
            params.uav5,params.uav6,params.uav7,params.uav8,...
            params.goal_plot, params.goal_traj, pos1,pos2,pos3,pos4,pos5,pos6,pos7,pos8,dynamic_goal.pos);

        % GIF保存
        frame = getframe(params.fig);
        im = frame2im(frame);
        [imind, cm] = rgb2ind(im, 256);
        if k == 1
            imwrite(imind, cm, params.gif_filename, 'gif', 'Loopcount', inf, 'DelayTime', params.dt);
        else
            imwrite(imind, cm, params.gif_filename, 'gif', 'WriteMode', 'append', 'DelayTime', params.dt);
        end

        fprintf('%.0f各无人机与目标点位距离%.1f%5s%.1f%5s%.1f%5s%.1f%5s%.1f%5s%.1f%5s%.1f\n',k,norm(pos1 - UVA_subTarget1),' ', ...
                norm(pos2 - UVA_subTarget2),' ',norm(pos3 - UVA_subTarget3),' ',norm(pos4 - UVA_subTarget4),' ', ...
                norm(pos5 - UVA_subTarget5),' ',norm(pos6 - UVA_subTarget6),' ',norm(pos7 - UVA_subTarget7),' ', ...
                norm(pos8 - UVA_subTarget8));

        if check_termination(dynamic_goal, k, params)
            for i = k+1:length(params.t)
                data_matrix(i,1) = data_matrix(i-1,1) + params.dt;
                data_matrix(i, 2:4) = dynamic_goal.pos;
                data_matrix(i, 8:10) = pos1;
                data_matrix(i, 14:16) = pos2;
                data_matrix(i, 20:22) = pos3;
                data_matrix(i, 26:28) = pos4;
                data_matrix(i, 32:34) = pos5;
                data_matrix(i, 38:40) = pos6;
                data_matrix(i, 44:46) = pos7;
                data_matrix(i, 50:52) = pos8;
                data_matrix(i, 5:7) = [0,0,0];
                data_matrix(i, 11:13) = [0,0,0];
                data_matrix(i, 17:19) = [0,0,0];
                data_matrix(i, 23:25) = [0,0,0];
                data_matrix(i, 29:31) = [0,0,0];
                data_matrix(i, 35:37) = [0,0,0];
                data_matrix(i, 41:43) = [0,0,0];
                data_matrix(i, 47:49) = [0,0,0];
                data_matrix(i, 53:55) = [0,0,0];
            end
            break;
        end
    end

    params.data_matrix = data_matrix;
    params.column_names = column_names;
end
