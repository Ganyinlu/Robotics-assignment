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

% 样本量
sample_num = 30000;
workplace_p = zeros(sample_num, 3);

% 计算机械臂工作空间
for k = 1:sample_num
    a1 = -178*ToRad + (178*ToRad - (-178*ToRad)) * rand;
    a2 = -178*ToRad + (178*ToRad - (-178*ToRad)) * rand;
    a3 = -178*ToRad + (178*ToRad - (-178*ToRad)) * rand;
    a4 = -178*ToRad + (178*ToRad - (-178*ToRad)) * rand;
    a5 = -178*ToRad + (178*ToRad - (-178*ToRad)) * rand;
    a6 = -360*ToRad + (360*ToRad - (-360*ToRad)) * rand;
    z = 10 + (800 - 10) * rand;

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

% 定义长方体范围
L = 2000; W = 2000; H = 2000;
center_x = 0; center_y = 1350; center_z = 0;
x_range = [center_x - L/2, center_x + L/2];
y_range = [center_y - W/2, center_y + W/2];
z_range = [center_z - H/2, center_z + H/2];

% 直接生成在长方体内的随机点作为小球中心
num_spheres = 10;
sphere_centers = zeros(num_spheres, 3);
for i = 1:num_spheres
    sphere_centers(i,1) = x_range(1) + (x_range(2)-x_range(1))*rand;
    sphere_centers(i,2) = y_range(1) + (y_range(2)-y_range(1))*rand;
    sphere_centers(i,3) = z_range(1) + (z_range(2)-z_range(1))*rand;
end

% 绘制机械臂工作空间
figure;
scatter3(workplace_p(:, 1), workplace_p(:, 2), workplace_p(:, 3), 1, 'r.');
hold on;

% 绘制长方体
faces = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 1 2 3 4; 5 6 7 8];
patch('Vertices', [x_range([1 2 2 1 1 2 2 1])', ...
                   y_range([1 1 2 2 1 1 2 2])', ...
                   z_range([1 1 1 1 2 2 2 2])'], ...
      'Faces', faces, 'FaceColor', [0.6, 0.8, 1], 'FaceAlpha', 0.1, 'EdgeColor', 'black');

% 绘制小球
radius = 50;
scatter3(sphere_centers(:, 1), sphere_centers(:, 2), sphere_centers(:, 3), ...
         100, 'b', 'filled');

% 保存小球中心
save('sphere_centers.txt', 'sphere_centers', '-ascii');

axis equal;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('机械臂工作空间与长方体内的小球');
grid on;
hold off;