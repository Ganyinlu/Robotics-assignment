
function rrt_JointSpace( workspace_limits, startJoints, goalJoints)
% 关节空间 RRT 路径规划（小球避障）
% ss: 小球信息矩阵
% r: 小球半径
% workspace_limits: 关节空间限制
% startJoints: 起始关节角度（当前机械臂状态）
% goalJoints: 目标关节角度（逆运动学求解结果）

global pose_end
hold on;


numJoints = 7; % 7DOF 机械臂
jointLimits = [-178, 178; -178, 135; -168, 158; -178, 178;10, 800; -178, 178; -360, 360]; % 关节角度限制
stepsize = 5; % 关节空间步长
threshold = 10; % 终点判定阈值
maxFailedAttempts = 10000;

% 初始化 RRT 树
RRTree = [startJoints, -1]; % startJoints 为角度，-1 为索引

pathFound = false;

% 绘制起始点和目标点的末端位置

% plot3(goal_end(1), goal_end(2), goal_end(3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);

% 主循环
for iter = 1:maxFailedAttempts
    % disp("进入");
    % 随机生成 sample 点
    if rand < 0.6
        sample = (rand(1, numJoints) .* (jointLimits(:, 2) - jointLimits(:, 1))') + jointLimits(:, 1)';
    else
        sample = goalJoints;
    end

    % 计算 sample 点的末端位姿
    sample_end = ur7dof_fk(sample(1), sample(2), sample(3), sample(4), sample(5), sample(6), sample(7));

    % 计算 RRT 树中每个节点到 sample_end 的距离
    distances = zeros(size(RRTree, 1), 1); % 初始化距离数组
    for i = 1:size(RRTree, 1)
        joint_angles = RRTree(i, 1:numJoints);
        pose_end = ur7dof_fk(joint_angles(1), joint_angles(2), joint_angles(3), joint_angles(4), joint_angles(5), joint_angles(6), joint_angles(7));
        distances(i) = distanceCost(pose_end', sample_end');
    end

    % 找到最小距离的节点索引
    [A, I] = min(distances);
    closestNode = RRTree(I, 1:numJoints); % 最近的节点

    % 扩展新节点
    direction = (sample - closestNode) / norm(sample - closestNode);
    newJoints = closestNode + stepsize * direction;
    newJoints_end = ur7dof_fk(newJoints(1), newJoints(2), newJoints(3), newJoints(4), newJoints(5), newJoints(6), newJoints(7));

    % disp("closestNode");
    % disp(closestNode);
    % disp("newJoints");
    % disp(newJoints);
    % 检查新节点是否在工作空间内
    if check_workspace_limits(newJoints, workspace_limits)
        RRTree = [RRTree; newJoints, I];
        
         goalJoints_end = ur7dof_fk(goalJoints(1), goalJoints(2), goalJoints(3), goalJoints(4), goalJoints(5), goalJoints(6), goalJoints(7));
        % 检查是否到达目标
      if norm(newJoints - goalJoints) < threshold
         pathFound = true;
          disp('找到路径');
         break;
     end

    end
end

% 逆向回溯路径
if pathFound
    path = goalJoints; % 初始化路径，包含目标节点
    prev = size(RRTree, 1); % 从目标节点开始回溯
    while prev > 0
        path = [RRTree(prev, 1:numJoints); path]; % 将父节点的关节角度添加到路径的开头
        prev = RRTree(prev, numJoints + 1); % 更新 prev 为父节点索引
        if prev == -1
            break; % 如果回溯到起始节点，终止循环
        end
    end

    % 可视化机械臂路径
    hold on;
    for i = 1:size(path, 1)
        theta = path(i, :);
        disp('路径找到的关节角');
       disp(path(i, :));
       disp('prev ,层数:');
       disp(I);
       ur7dofdh(theta(1), theta(2), theta(3), theta(4), theta(5), theta(6), theta(7),1);

     
 % 绘制球体
 sphere_radius = 50;
  filename = '3.txt'; % 确保文件在当前路径下
  sphere_centers = load(filename); % 读取文件中的坐标
  num_spheres = size(sphere_centers, 1); % 球体数量



% 绘制球体
for i = 1:num_spheres
    [x, y, z] = sphere;
    surf(sphere_radius * x + sphere_centers(i, 1), ...
         sphere_radius * y + sphere_centers(i, 2), ...
         sphere_radius * z + sphere_centers(i, 3), ...
         'FaceAlpha', 0.5, 'EdgeColor', 'none');
end
     hold on; % 保持当前图形
    end

end
