% function move_base()
% % EXECUTE_BASE_MOVEMENT 执行基座旋转和沿Y轴移动
% %   功能：
% %     1. 将基座旋转90度（使机械臂X轴对准世界坐标系Y轴）
% %     2. 沿新X轴（世界Y轴）移动1350mm
% %     3. 可视化整个运动过程
% 
% global Link;
% 
% % 机械臂初始参数
% th0 = 90;   % 基座旋转角度(度)
% d0 = 1350;  % 目标移动量(mm)
% th1 = 0; th2 = 0; th3 = 0; th4 = 0; 
% d1 = 109; th5 = 0; th6 = 0;
% filename = 'sphere_centers.txt';
% original_sphere_centers = load(filename);
% num_spheres = size(original_sphere_centers, 1);
% 
% % 1. 基座旋转到位（分步可视化）
% fprintf('正在旋转基座90度...\n');
% for theta = linspace(0, th0, 20)
%     ur7dofdh2(theta, 0, th1, th2, th3, th4, d1, th5, th6, 1);
%     buildball(num_spheres, original_sphere_centers, 50);
%         draw_container_box();
%     title(sprintf('基座旋转: %.1f°', theta));
%     % drawnow;
% 
% end
% 
% % 2. 沿Y轴插值移动
% fprintf('正在沿Y轴移动基座...\n');
% for step = linspace(0, d0, 50)
%     ur7dofdh2(th0, step, th1, th2, th3, th4, d1, th5, th6, 1);
%     buildball(num_spheres, original_sphere_centers, 50);
%         draw_container_box();
%     title(sprintf('基座移动: %.1f/%.1f mm', step, d0));
%     % drawnow;
% 
% end
% 
% % 3. 完成提示
% title('基座运动完成');
% fprintf('基座已旋转90度并沿Y轴移动%.1fmm\n', d0);
% end
% 
% 
% 
% 
% 
% %绘制长方体
% function draw_container_box()
%     % 容器尺寸 (单位：mm)
%     box_length = 2000;  % x轴方向
%     box_width = 1000;   % y轴方向
%     box_height = 2000;  % z轴方向
%     center = [0, 850, 0]; % 中心坐标 [x,y,z]
% 
%     % 计算8个顶点
%     vertices = [
%         center(1)-box_length/2, center(2)-box_width/2, center(3)-box_height/2; % 1
%         center(1)+box_length/2, center(2)-box_width/2, center(3)-box_height/2; % 2
%         center(1)+box_length/2, center(2)+box_width/2, center(3)-box_height/2; % 3
%         center(1)-box_length/2, center(2)+box_width/2, center(3)-box_height/2; % 4
%         center(1)-box_length/2, center(2)-box_width/2, center(3)+box_height/2; % 5
%         center(1)+box_length/2, center(2)-box_width/2, center(3)+box_height/2; % 6
%         center(1)+box_length/2, center(2)+box_width/2, center(3)+box_height/2; % 7
%         center(1)-box_length/2, center(2)+box_width/2, center(3)+box_height/2; % 8
%     ];
% 
%     % 定义12条边（每边单独绘制）
%     edges = [
%         1 2; 2 3; 3 4; 4 1; % 底面
%         5 6; 6 7; 7 8; 8 5; % 顶面
%         1 5; 2 6; 3 7; 4 8; % 侧棱
%     ];
% 
%     % 绘制彩色边框
% 
%     for i = 1:size(edges,1)
%         plot3(vertices(edges(i,:),1), vertices(edges(i,:),2), vertices(edges(i,:),3), ...
%              'Color',[1 0 0] , 'LineWidth', 2.5);
%     end
% 
% 
% end


function move_base()
    global Link;

    % 基座运动参数
    th0 = 90;     % 初始旋转角度
    d0 = 1350;    % 平移距离
    th1 = 0; th2 = 0; th3 = 0; th4 = 0;
    d1 = 109; th5 = 0; th6 = 0;

    filename = 'sphere_centers.txt';
    original_sphere_centers = load(filename);
    num_spheres = size(original_sphere_centers, 1);

    %% ------- 第一步：基座旋转90° -------
    fprintf('正在旋转基座90度...\n');
    for theta = linspace(0, 90, 20)
        ur7dofdh2(theta, 0,th1, th2, th3, th4, d1, th5, th6, 1);
        buildball(num_spheres, original_sphere_centers, 50);
        draw_container_box();
        title(sprintf('基座旋转: %.1f°', theta));

    end

    %% ------- 第二步：基座沿Y轴平移 -------
    fprintf('正在沿Y轴移动基座...\n');
    for step = linspace(0, d0, 50)
        ur7dofdh2(th0, step, th1, th2, th3, th4, d1, th5, th6, 1);
        buildball(num_spheres, original_sphere_centers, 50);
        draw_container_box();
        title(sprintf('基座移动: %.1f/%.1f mm', step, d0));
       
    end

    %% ------- 第三步：基座逆转-90° -------
    fprintf('正在将基座旋转回原方向...\n');
    for theta = linspace(0,-90, 20)
        ur7dofdh2(th0, d0, theta, th2, th3, th4, d1, th5, th6, 1);
        buildball(num_spheres, original_sphere_centers, 50);
        draw_container_box();
        title(sprintf('基座逆旋转: %.1f°', theta));
       
    end

    title('基座运动完成');
    fprintf('基座已旋转90°、沿Y轴移动 %.1f mm，并逆转回原方向\n', d0);
end




function draw_container_box()
    % 容器尺寸 (单位：mm)
    box_length = 2000;  % x轴方向
    box_width = 1000;   % y轴方向
    box_height = 2000;  % z轴方向
    center = [0, 850, 0]; % 中心坐标 [x,y,z]

    % 计算8个顶点
    vertices = [
        center(1)-box_length/2, center(2)-box_width/2, center(3)-box_height/2; % 1
        center(1)+box_length/2, center(2)-box_width/2, center(3)-box_height/2; % 2
        center(1)+box_length/2, center(2)+box_width/2, center(3)-box_height/2; % 3
        center(1)-box_length/2, center(2)+box_width/2, center(3)-box_height/2; % 4
        center(1)-box_length/2, center(2)-box_width/2, center(3)+box_height/2; % 5
        center(1)+box_length/2, center(2)-box_width/2, center(3)+box_height/2; % 6
        center(1)+box_length/2, center(2)+box_width/2, center(3)+box_height/2; % 7
        center(1)-box_length/2, center(2)+box_width/2, center(3)+box_height/2; % 8
    ];

    % 定义12条边（每边单独绘制）
    edges = [
        1 2; 2 3; 3 4; 4 1; % 底面
        5 6; 6 7; 7 8; 8 5; % 顶面
        1 5; 2 6; 3 7; 4 8; % 侧棱
    ];

    % 绘制彩色边框

    for i = 1:size(edges,1)
        plot3(vertices(edges(i,:),1), vertices(edges(i,:),2), vertices(edges(i,:),3), ...
             'Color',[1 0 0] , 'LineWidth', 2.5);
    end


end

