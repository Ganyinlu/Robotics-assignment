close all;
clear;
hold on;
global T_BASE_FINAL

%5.20yl分支进行更改


% ============ 视角初始化和锁定 =============
figure(1); clf;
view(3);
axis equal;
axis([-1000 2000 -500 2500 -200 1500]);  % 可根据场景调整
camproj('perspective');
camtarget([0 1350 0]);                   % 看向新基座
campos([3000 1350 1000]);               % 相机位置：右前方视角
camup([0 0 1]);
set(gca, 'CameraViewAngleMode', 'manual');
set(gca, 'CameraPositionMode', 'manual');
set(gca, 'CameraTargetMode', 'manual');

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

fileID = fopen('joint_angles.txt', 'w'); % 写入模式
if fileID == -1
    error('无法打开文件 joint_angles.txt');
end

filename = 'sphere_centers.txt';
original_sphere_centers = load(filename);
num_spheres = size(original_sphere_centers, 1);

%% ------- 抓取 y < 1350 的小球 -------
graspable_centers = original_sphere_centers(original_sphere_centers(:,2) < 1350, :);
i = 1;

while i <= 10 && i <= size(graspable_centers, 1)

    target_position = graspable_centers(i, :);
    [~, idx_in_original] = ismember(target_position, original_sphere_centers, 'rows');
    if idx_in_original == 0
        warning('无法在原始小球列表中找到目标点，跳过');
        i = i + 1;
        continue;
    end

    joint_angles = ikwuxianwei(target_position, initial_point);
    obstacle_centers = original_sphere_centers;
    obstacle_centers(idx_in_original, :) = [];

    path = rrt3(workspace_limits, initial_point, joint_angles, obstacle_centers, sphere_radius, i);
    view(3);

    if ~isempty(path)
        exec_start = tic;
        execute_forward_path(num_spheres, path, original_sphere_centers);
        exec_time = toc(exec_start);
        fprintf('机械臂运动总耗时: %.3f秒\n', exec_time);

        original_sphere_centers(idx_in_original, :) = [];
        graspable_centers(i, :) = [];
        update_txt_file('sphere_centers.txt', original_sphere_centers);
        num_spheres = num_spheres - 1;

        execute_return_path(num_spheres, path, original_sphere_centers);
        fprintf(fileID, '%.6f %.6f %.6f %.6f %.6f %.6f %.6f\n', joint_angles);
    else
        fprintf('路径规划失败，跳过目标点 %d\n', i);
        i = i + 1;
        continue;
    end

    i = 1;
end

%% ------- 移动基座 -------
disp('准备进行基座移动...');
move_base(); % <- 你要提供的函数
disp('基座移动完成');
R = [0 -1 0;
     1  0 0;
     0  0 1];  % 逆时针旋转90度
T = [0; 1350; 0];  % 平移1350mm
T_BASE_FINAL = [R, T];  % 3x4 变换矩阵
%% ------- 抓取 y > 1350 的小球 -------
new_original_sphere_centers=transform_spheres_to_base_frame(original_sphere_centers)
%graspable_centers = new_original_sphere_centers(new_original_sphere_centers(:,2) > 1350, :);
%graspable_centers = original_sphere_centers(original_sphere_centers(:,2) > 1350, :);
graspable_centers=new_original_sphere_centers
i = 1;

while i <= 10 && i <= size(graspable_centers, 1)
   disp(1);
    target_position = graspable_centers(i, :);
    % [~, idx_in_original] = ismember(target_position, original_sphere_centers, 'rows');
    [~, idx_in_original] = ismember(target_position, new_original_sphere_centers, 'rows');
    if idx_in_original == 0
        warning('无法在原始小球列表中找到目标点，跳过');
        i = i + 1;
        continue;
    end

    joint_angles = ikwuxianwei(target_position, initial_point);
    % obstacle_centers = original_sphere_centers;
    % obstacle_centers(idx_in_original, :) = [];
    obstacle_centers = transform_spheres_to_base_frame(original_sphere_centers);
obstacle_centers(idx_in_original, :) = [];
   % initial_point2= get_current_joint_angles();
    %initial_point2
    path = rrt3(workspace_limits, initial_point, joint_angles, obstacle_centers, sphere_radius, i);
    if isempty(path)
    fprintf('路径规划失败，跳过目标点 %d\n', i);
    i = i + 1;
    continue;
else
    fprintf('路径规划成功，开始执行路径...\n');
end
    view(3);

    if ~isempty(path)
        exec_start = tic;
        execute_forward_path2(num_spheres, path, new_original_sphere_centers);
        exec_time = toc(exec_start);
        fprintf('机械臂运动总耗时: %.3f秒\n', exec_time);

        original_sphere_centers(idx_in_original, :) = [];
        graspable_centers(i, :) = [];
        update_txt_file('sphere_centers.txt', original_sphere_centers);
        num_spheres = num_spheres - 1;

        execute_return_path2(num_spheres, path, new_original_sphere_centers);
        fprintf(fileID, '%.6f %.6f %.6f %.6f %.6f %.6f %.6f\n', joint_angles);
    else
        fprintf('路径规划失败，跳过目标点 %d\n', i);
        i = i + 1;
        continue;
    end

    i = 1;
end

fclose(fileID);
disp('所有关节角度已保存到 joint_angles.txt');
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






%基座移动后
function execute_forward_path2(num_spheres,path, centers)
trajectory = [];


    for step = 1:size(path,1)
        theta = path(step,:);
        ur7dof3(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7), 1);
        buildball(num_spheres,centers, 50);
         draw_container_box();

        end_pos = ur7dof_fk(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7)); % 需要实现这个函数
        trajectory = [trajectory; end_pos(1:3)'];

        % 实时绘制轨迹（红点表示）
        plot3(end_pos(1), end_pos(2), end_pos(3), 'r.', 'MarkerSize', 10);


    end
    plot3(trajectory(:,1), trajectory(:,2), trajectory(:,3), 'b-');
end



% 应用基座变换的函数
function transformed_point = transform_to_new_base(point)
    global T_BASE_FINAL
    R = T_BASE_FINAL(:, 1:3);  % 旋转矩阵
    T = T_BASE_FINAL(:, 4);     % 平移向量

    % 变换后的点
    transformed_point = (R * point' + T)';
end


function execute_return_path2(num_spheres,path, centers)
    reverse_path = flipud(path);
    for step = 1:size(reverse_path,1)
        theta = reverse_path(step,:);
         ur7dof3(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7), 1);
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


function joints = get_current_joint_angles()
    global Link
    joints = [Link(2).th, Link(3).th, Link(4).th, Link(5).th, Link(6).dz, Link(7).th, Link(8).th] * 180 / pi;
end

