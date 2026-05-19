function [path, explored_points] = rrt3(workspace_limits, startJoints,  goalJoints,obstacle_center, obstacle_radius,index)
    % RRT 关节空间路径规划（7 关节）
    start_time = tic;
    max_iterations = 10000; % 最大迭代次数
    step_size = 20;          % 每步移动的关节变化量
    goal_tolerance = 0.5;     % 目标点容差（关节角度差）
    
    % 关节角度限制（单位：度）
    joint_limits = [
        -178, 178;
        -178, 178;   
        -178, 178; 
        -178, 178;   
        10, 800; 
        -178, 178; 
        -360, 360; 
    ];

    % 初始化 RRT 树
    tree = startJoints;         
    parents = 0;            
    explored_points = startJoints; 
    
    for iter = 1:max_iterations

       if rand < 0.8
        % 在 7 维关节角度范围内进行随机采样
        q_rand = rand(1, 7) .* (joint_limits(:,2) - joint_limits(:,1))' + joint_limits(:,1)';
      else
        % 增加目标点采样概率
        q_rand =goalJoints;  
      end
        
        
        % 找到最近的节点
        nearest_idx = nearest_node(tree, q_rand);
        q_nearest = tree(nearest_idx, :);
        
        % 生成新节点，受关节角度限制
        q_new = gen_node(q_nearest, q_rand, step_size, joint_limits);
        
        % 检查是否越界 & 是否碰撞
        if check_workspace_limits(q_new, workspace_limits) && ~check_collision(q_new, obstacle_center, obstacle_radius)
            % 添加新节点
            tree = [tree; q_new];
            parents = [parents; nearest_idx];
            explored_points = [explored_points; q_new];


         % 自适应调整步长
            if norm(q_new - goalJoints) < 5
                step_size=3;
            end

            
            % 检查是否到达目标
            if norm(q_new - goalJoints) < goal_tolerance
                comp_time = toc(start_time);
                % 只记录本次调用的耗时
            fprintf('路径规划耗时: %.3f 秒\n', comp_time);
                break;
                
            end
        end
    end
    
   
    % 回溯路径
    backtrack_start = tic;
    path =  goalJoints;
    current_idx = size(tree, 1);
    while current_idx > 0
        path = [tree(current_idx, :); path];
        current_idx = parents(current_idx);
    end
    backtrack_time = toc(backtrack_start);
    fprintf('回溯路径耗时: %.3f 秒\n', backtrack_time );


    %平滑路径
    if size(path, 1) > 2
        original_points = 1:size(path, 1);
        interpolated_points = linspace(1, size(path, 1), size(path, 1)*3); % 插值5倍
        path_smooth = zeros(length(interpolated_points), 7);
        
        for i = 1:7
            path_smooth(:,i) = interp1(original_points, path(:,i), interpolated_points, 'spline');
            path_smooth(:,i) = max(joint_limits(i,1), min(joint_limits(i,2), path_smooth(:,i)));
        end
        
        path = path_smooth;
         

    end
disp('RRT 路径生成完成');

% execute_path_only(path_smooth);

end
    
   



function q_new = gen_node(q_nearest, q_rand, step_size, joint_limits)
    direction = q_rand - q_nearest;
    distance = norm(direction);
    q_new = q_nearest + (direction / distance) * min(step_size, distance);
    
    % 应用关节角度限制
    for i = 1:length(q_new)
        q_new(i) = max(joint_limits(i,1), min(joint_limits(i,2), q_new(i)));
    end
end





% 定义检查碰撞的函数
function in_collision = check_collision(point, obstacle_center, obstacle_radius)
%应用前向运动学
    point_end=ur7dof_fk(point(1),point(2),point(3),point(4),point(5),point(6),point(7));%末端防碰撞
                                                                                        %连杆防碰撞  
   % in_collision = norm(point_end - obstacle_center) < obstacle_radius+3;
    
    %obstacle_center是一个矩阵


    distances = vecnorm(obstacle_center - point_end', 2, 2);
    in_collision = any(distances < obstacle_radius + 3);
    
end



function nearest_idx = nearest_node(tree, q_rand)
    tempDis = inf;
    for k1 = 1:size(tree, 1)
        dis = norm(q_rand - tree(k1, :));
        if tempDis > dis
            tempDis = dis;
            index = k1;
        end    
    end
    nearest_idx = index;
end





