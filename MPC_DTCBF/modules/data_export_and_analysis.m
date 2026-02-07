function data_export_and_analysis(params)
    data_matrix = params.data_matrix;
    column_names = params.column_names;

    data_table = array2table(data_matrix, 'VariableNames', column_names);

    filename = sprintf('UVA_Positions_%s.xlsx', datestr(now,'yyyymmdd_HHMMSS'));
    writetable(data_table, filename);

    fprintf('无人机位置数据已保存至：%s\n', filename);

    figure('Name','无人机三维运动轨迹','Color','w','Position',[100 100 1200 800]);
    xlim(params.map_limits(1,:));
    ylim(params.map_limits(2,:));
    zlim(params.map_limits(3,:));
    hold on; grid on; axis equal;

    colors = lines(params.M+1);
    for UVA_id = 1:params.M+1
        x = data_table.(sprintf('UVA%d_X',UVA_id));
        y = data_table.(sprintf('UVA%d_Y',UVA_id));
        z = data_table.(sprintf('UVA%d_Z',UVA_id));
        if UVA_id == 1
            plot3(x, y, z, 'Color', colors(UVA_id,:), 'LineWidth', 2.5, 'LineStyle', '--');
        else
            plot3(x, y, z, 'Color', colors(UVA_id,:), 'LineWidth', 1.5);
        end
    end

    xlabel('X坐标(m)'); ylabel('Y坐标(m)'); zlabel('Z坐标(m)');
    title('多无人机协同围捕三维轨迹');
    legend('Target','UVA1','UVA2','UVA3','UVA4','UVA5','UVA6','UVA7','UVA8');
    view(45,30);

    figure('Name','坐标时间序列','Color','w','Position',[100 100 1400 600]);

    subplot(3,1,1); hold on; grid on;
    for UVA_id = 1:params.M+1
        if UVA_id == 1
            plot(data_table.Time, data_table.(sprintf('UVA%d_X',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',2,'LineStyle','--');
        else
            plot(data_table.Time, data_table.(sprintf('UVA%d_X',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',1.5);
        end
    end
    title('X坐标时间序列'); xlabel('时间(s)'); ylabel('位置(m)');

    subplot(3,1,2); hold on; grid on;
    for UVA_id = 1:params.M+1
        if UVA_id == 1
            plot(data_table.Time, data_table.(sprintf('UVA%d_Y',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',2,'LineStyle','--');
        else
            plot(data_table.Time, data_table.(sprintf('UVA%d_Y',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',1.5);
        end
    end
    title('Y坐标时间序列'); xlabel('时间(s)'); ylabel('位置(m)');

    subplot(3,1,3); hold on; grid on;
    for UVA_id = 1:params.M+1
        if UVA_id == 1
            plot(data_table.Time, data_table.(sprintf('UVA%d_Z',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',2,'LineStyle','--');
        else
            plot(data_table.Time, data_table.(sprintf('UVA%d_Z',UVA_id)),...
             'Color', colors(UVA_id,:),'LineWidth',1.5);
        end
    end
    title('Z坐标时间序列'); xlabel('时间(s)'); ylabel('位置(m)');
    legend('Target','UVA1','UVA2','UVA3','UVA4','UVA5','UVA6','UVA7','UVA8');

    figure('Name','速度时间序列','Color','w','Position',[100 100 800 600]);
    hold on; grid on;

    for UVA_id = 1:params.M+1
        vx = data_table.(sprintf('UVA%d_Xvel',UVA_id));
        vy = data_table.(sprintf('UVA%d_Yvel',UVA_id));
        vz = data_table.(sprintf('UVA%d_Zvel',UVA_id));
        total_vel = sqrt(vx.^2 + vy.^2 + vz.^2);

        if UVA_id == 1
            plot(data_table.Time, total_vel, 'Color', colors(UVA_id,:), 'LineWidth', 2, 'LineStyle', '--');
        else
            plot(data_table.Time, total_vel, 'Color', colors(UVA_id,:), 'LineWidth', 1.5);
        end
    end

    title('各无人机速度变化');
    xlabel('时间(s)');
    ylabel('速度(m/s)');
    legend_names = {'Target'};
    for i = 1:params.M
        legend_names{end+1} = sprintf('UVA%d', i);
    end
    legend(legend_names);
    grid on;

    figure('Name','无人机与最近障碍物距离','Color','w','Position',[100 100 800 600]);
    hold on; grid on;

    for UVA_id = 2:params.M+1
        Ux = data_table.(sprintf('UVA%d_X',UVA_id));
        Uy = data_table.(sprintf('UVA%d_Y',UVA_id));
        Uz = data_table.(sprintf('UVA%d_Z',UVA_id));

        min_distances = zeros(size(Ux));
        for t = 1:length(Ux)
            uav_pos = [Ux(t), Uy(t), Uz(t)];
            distances = zeros(size(params.obs_pos,1), 1);
            for i = 1:size(params.obs_pos,1)
                distances(i) = norm(uav_pos - params.obs_pos(i,:)) - params.obs_radius(i);
            end
            min_distances(t) = min(distances);
        end

        plot(data_table.Time, min_distances, 'Color', colors(UVA_id,:), 'LineWidth', 1.5);
    end

    title('各无人机与最近障碍物距离');
    xlabel('时间(s)');
    ylabel('距离(m)');
    legend_names = {};
    for i = 1:params.M
        legend_names{end+1} = sprintf('UVA%d', i);
    end
    legend(legend_names);
    grid on;

    yline(params.safety_margin, 'r--', 'LineWidth', 1.5, 'Label', '安全距离0.3');

    figure('Name','γ值时间序列','Color','w','Position',[100 100 800 600]);
    hold on; grid on;

    for UVA_id = 2:params.M+1
        Ux = data_table.(sprintf('UVA%d_X',UVA_id));
        Uy = data_table.(sprintf('UVA%d_Y',UVA_id));
        Uz = data_table.(sprintf('UVA%d_Z',UVA_id));

        min_distances = zeros(size(Ux));
        for t = 1:length(Ux)
            uav_pos = [Ux(t), Uy(t), Uz(t)];
            distances = zeros(size(params.obs_pos,1), 1);
            for i = 1:size(params.obs_pos,1)
                distances(i) = norm(uav_pos - params.obs_pos(i,:)) - params.obs_radius(i);
            end
            min_distances(t) = min(distances);
        end
        gamma = 0.5 * (1 + erf(0.3 * (min_distances - 4)));
        plot(data_table.Time, gamma, 'Color', colors(UVA_id,:), 'LineWidth', 1.5);
    end

    title('各无人机γ值随时间变化');
    xlabel('时间(s)');
    ylabel('\gamma 值');
    legend_names = {};
    for i = 1:params.M
        legend_names{end+1} = sprintf('UVA%d', i);
    end
    legend(legend_names);
    grid on;
    ylim([0 1]);

    figure('Name','各无人机与目标距离','Color','w','Position',[100 100 800 600]);
    hold on; grid on;

    Tx = data_table.(sprintf('UVA1_X'));
    Ty = data_table.(sprintf('UVA1_Y'));
    Tz = data_table.(sprintf('UVA1_Z'));

    for UVA_id = 2:params.M+1
        Ux = data_table.(sprintf('UVA%d_X',UVA_id));
        Uy = data_table.(sprintf('UVA%d_Y',UVA_id));
        Uz = data_table.(sprintf('UVA%d_Z',UVA_id));
        dis = sqrt((Tx-Ux).^2 + (Ty-Uy).^2 + (Tz-Uz).^2);
        plot(data_table.Time, dis, 'Color', colors(UVA_id,:), 'LineWidth', 1.5);
    end

    title('各无人机与目标距离');
    xlabel('时间(s)');
    ylabel('距离(m)');
    legend('UVA1','UVA2','UVA3','UVA4','UVA5','UVA6','UVA7','UVA8');
    grid on;
end
