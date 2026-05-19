
clc; clear; close all;

global Link

ToDeg = 180/pi;
ToRad= pi/180;
UX = [1 0 0]';
UY = [0 1 0]';
UZ = [0 0 1]';
Link = struct('name', 'Body', 'th', 0, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);     % az
Link(1) = struct('name', 'Base', 'th', 0*ToRad, 'dz', 0, 'dx', 0, 'alf', 0*ToRad, 'az', UZ);   
Link(2) = struct('name', 'J1', 'th', 0*ToRad, 'dz', 200.25, 'dx', 0, 'alf', 90*ToRad, 'az', UZ); 
Link(3) = struct('name', 'J2', 'th', 90*ToRad, 'dz', 0, 'dx', 956.25, 'alf', 0*ToRad, 'az', UZ); 
Link(4) = struct('name', 'J3', 'th', 0*ToRad, 'dz', 0, 'dx', 882, 'alf', 0*ToRad, 'az', UZ); 
Link(5) = struct('name', 'J4', 'th', 0*ToRad, 'dz', 245.25, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 
Link(6) = struct('name', 'J5', 'th', -90*ToRad, 'dz', 245.25, 'dx', 0, 'alf', -90*ToRad, 'az', UZ);    
Link(7) = struct('name', 'J6', 'th', 0*ToRad, 'dz', 211.5, 'dx', 0, 'alf', 90*ToRad, 'az', UZ);          
Link(8) = struct('name', 'J7', 'th', 0*ToRad, 'dz', 184.5, 'dx', 0, 'alf', 0*ToRad, 'az', UZ); 

% 角度转换
ToRad = pi / 180;

% 关节角度范围
% a1_min = -178*ToRad; a1_max = 178*ToRad;
% a2_min = -178*ToRad; a2_max = 135*ToRad;
% a3_min = -168*ToRad; a3_max = 158*ToRad;
% a4_min = -178*ToRad; a4_max = 178*ToRad;
% %a5_min = -178*ToRad; a5_max = 178*ToRad;
% a5_min = -360*ToRad; a5_max = 360*ToRad;
% a6_min = -360*ToRad; a6_max = 360*ToRad;
% z_min = 10; z_max = 800;


a1_min = -178*ToRad; a1_max = 178*ToRad;
a2_min = -178*ToRad; a2_max = 178*ToRad;%会超过关节限位
a3_min = -178*ToRad; a3_max = 178*ToRad;
a4_min = -178*ToRad; a4_max = 178*ToRad;
a5_min = -178*ToRad; a5_max = 178*ToRad;
% a5_min = -360*ToRad; a5_max = 360*ToRad;
a6_min = -360*ToRad; a6_max = 360*ToRad;
z_min = 10; z_max = 800; % 伸缩关节范围

% 关节角度范围
% a1_min = -360*ToRad; a1_max = 360*ToRad;
% a2_min = -360*ToRad; a2_max = 360*ToRad;
% a3_min = -360*ToRad; a3_max = 360*ToRad;
% a4_min = -360*ToRad; a4_max = 360*ToRad;
% a5_min = -360*ToRad; a5_max = 360*ToRad;
% a6_min = -360*ToRad; a6_max = 360*ToRad;
% z_min = 10; z_max = 800;


% 样本量
sample_num = 30000;
workplace_p = zeros(sample_num, 3);

% 计算机械臂工作空间
for k = 1:sample_num
    a1 = a1_min + (a1_max - a1_min) * rand;
    a2 = a2_min + (a2_max - a2_min) * rand;
    a3 = a3_min + (a3_max - a3_min) * rand;
    a4 = a4_min + (a4_max - a4_min) * rand;
    a5 = a5_min + (a5_max - a5_min) * rand;
    a6 = a6_min + (a6_max - a6_min) * rand;
    z = z_min + (z_max - z_min) * rand;

    Link(2).th = a1;
    Link(3).th = a2;
    Link(4).th = a3;
    Link(5).th = a4;
    Link(6).dz = z;
    Link(7).th = a5;
    Link(8).th = a6;

    T_total = eye(4);
    for i = 1:8
        Matrix_DH_Ln(i);
    end
    for i = 2:8
        T_total = T_total * Link(i).A;
    end

    workplace_p(k, :) = T_total(1:3, 4);
end

% 保存所有工作空间点
save('workplace_points.mat', 'workplace_p');

% **定义长方体范围**
L = 2000; W = 1000; H = 2000;
center_x = 0; center_y = 850; center_z = 0;
x_range = [center_x - L/2, center_x + L/2];
y_range = [center_y - W/2, center_y + W/2];
z_range = [center_z - H/2, center_z + H/2];

% **筛选出位于长方体内部的工作空间点**
inside_idx = ...
    (workplace_p(:,1) >= x_range(1) & workplace_p(:,1) <= x_range(2)) & ...
    (workplace_p(:,2) >= y_range(1) & workplace_p(:,2) <= y_range(2)) & ...
    (workplace_p(:,3) >= z_range(1) & workplace_p(:,3) <= z_range(2));

workplace_inside = workplace_p(inside_idx, :);

% **绘制机械臂工作空间**
figure;
scatter3(workplace_p(:, 1), workplace_p(:, 2), workplace_p(:, 3), 1, 'r.');
hold on;

% **绘制长方体**
faces = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 1 2 3 4; 5 6 7 8];
patch('Vertices', [x_range([1 2 2 1 1 2 2 1])', ...
                   y_range([1 1 2 2 1 1 2 2])', ...
                   z_range([1 1 1 1 2 2 2 2])'], ...
      'Faces', faces, 'FaceColor', [0.6, 0.8, 1], 'FaceAlpha', 0.1, 'EdgeColor', 'black');

% **选取 num_spheres 个点作为小球中心**
num_spheres = 10;
if size(workplace_inside, 1) >= num_spheres
    random_indices = randperm(size(workplace_inside, 1), num_spheres);
    sphere_centers = workplace_inside(random_indices, :);
else
    warning('可用点不足，减少小球数量！');
    sphere_centers = workplace_inside; % 直接使用所有可用点
end

% **绘制小球**
radius = 50;
scatter3(sphere_centers(:, 1), sphere_centers(:, 2), sphere_centers(:, 3), ...
         100, 'b', 'filled');

% **保存小球中心**
save('sphere_centers.txt', 'sphere_centers', '-ascii');

axis equal;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('机械臂工作空间与长方体内的小球');
grid on;
hold off;

