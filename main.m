
close all;
clear;
hold on;

 
% % 定义球体的参数
 sphere_radius = 50; % 球体半径

workspace_limits = [-178, 178; -178, 178; -178, 178; -178, 178; 10, 800; -178, 178; -360, 360];


% 机械臂初始参数
d1 = 109;
th1 = 0;
th2 = 0;
th3 = 0;
th4 = 0;
th5 = 0;
% 打开文件
th6 = 0;
stp = 5;
dtime = 0.02;
initial_point = [th1, th2, th3, th4, d1, th5, th6]; % 初始关节角度

fileID = fopen('joint_angles.txt', 'w'); % 'w' 表示写入模式
if fileID == -1
    error('无法打开文件 joint_angles.txt');
end
     i=1;
    filename = 'sphere_centers.txt'; % 确保文件在当前路径下
   original_sphere_centers = load(filename);
 num_spheres = size( original_sphere_centers, 1);
while i <= 10 && i <= size(original_sphere_centers, 1)%当剩下只有4个时会报错
        
   
    filename = 'sphere_centers.txt'; % 确保文件在当前路径下
   original_sphere_centers = load(filename);
                                               % 读取文件中的坐标
    num_spheres = size( original_sphere_centers, 1); % 球体数量
    target_position = original_sphere_centers(i, :);
     % 调用逆运动学函数
    joint_angles =ikwuxianwei(target_position, initial_point);% 计算逆运动学
    obstacle_centers =  original_sphere_centers(setdiff(1:num_spheres, i), :);
    path=rrt3( workspace_limits, initial_point, joint_angles,obstacle_centers,sphere_radius,i);
   


view(3);
     if ~isempty(path)
        % pause;
        % 正向运动（显示所有小球）
        exec_start = tic;
        execute_forward_path(num_spheres,path, original_sphere_centers);
        exec_time = toc(exec_start);
        fprintf('机械臂运动总耗时: %.3f秒\n', exec_time);
        % 删除小球并更新数据
        original_sphere_centers(i,:) = [];
        %save('sphere_centers.txt', 'original_sphere_centers', '-ascii');
        update_txt_file('sphere_centers.txt', original_sphere_centers);
        num_spheres = num_spheres - 1;

        % 反向运动（显示剩余小球）
        execute_return_path(num_spheres,path, original_sphere_centers);
    end

    % 将关节角度写入文件
    fprintf(fileID, '%.6f %.6f %.6f %.6f %.6f %.6f %.6f\n', joint_angles);

  end
% end
% 关闭文件
fclose(fileID);
disp('所有小球的关节角度已保存到 joint_angles.txt');

% 保持图形窗口
pause;
hold on;

function update_txt_file(filename, updated_centers)
    % 打开文件以写入更新后的坐标
    fileID = fopen(filename, 'w');
    if fileID == -1
        error('无法打开文件 %s', filename);
    end

    % 将更新后的小球中心坐标写入文件
    for i = 1:size(updated_centers, 1)
        fprintf(fileID, '%.6f %.6f %.6f\n', updated_centers(i, 1), updated_centers(i, 2), updated_centers(i, 3));
    end

    % 关闭文件
    fclose(fileID);
end

function execute_forward_path(num_spheres,path, centers)
trajectory = [];

    
    for step = 1:size(path,1)
        theta = path(step,:);
        ur7dofdh(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7), 1);
        buildball(num_spheres,centers, 50);
         draw_container_box();
         
        end_pos = ur7dof_fk(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7)); % 需要实现这个函数
        trajectory = [trajectory; end_pos(1:3)'];
        
        % 实时绘制轨迹（红点表示）
        plot3(end_pos(1), end_pos(2), end_pos(3), 'r.', 'MarkerSize', 10);
        
        
    end
    plot3(trajectory(:,1), trajectory(:,2), trajectory(:,3), 'b-');
end

function execute_return_path(num_spheres,path, centers)
    reverse_path = flipud(path);
    for step = 1:size(reverse_path,1)
        theta = reverse_path(step,:);
         ur7dofdh(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7), 1);
        buildball(num_spheres,centers, 50);
        draw_container_box();
    end
end



%绘制长方体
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