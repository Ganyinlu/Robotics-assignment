function  buildball(num_spheres,  sphere_centers , sphere_radius)
  %sphere_radius = 50;
  % filename = '1.txt'; % 确保文件在当前路径下
  % sphere_centers = load(filename); % 读取文件中的坐标
  % num_spheres = size(sphere_centers, 1); % 球体数量

% 绘制球体
for i = 1:num_spheres
    [x, y, z] = sphere;
    surf(sphere_radius * x + sphere_centers(i, 1), ...
         sphere_radius * y + sphere_centers(i, 2), ...
         sphere_radius * z + sphere_centers(i, 3), ...
         'FaceAlpha', 0.5, 'EdgeColor', 'none');
    
end
end