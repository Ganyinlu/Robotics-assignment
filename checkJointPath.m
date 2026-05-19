%% checkJointPath.m
function feasible = checkJointPath(n, newjoints, circleCenter, r) % n是起点
    
    feasible = true;

    % 计算机械臂末端的位姿
   newPos= ur7dof_fk(newjoints(1), newjoints(2), newjoints(3), newjoints(4), newjoints(5), newjoints(6), newjoints(7)); 
   startpos= ur7dof_fk(n(1), n(2), n(3), n(4), n(5), n(6), n(7)); 
    % 计算移动方向向量并单位化
    movingVec = [newPos(1)-startpos(1), newPos(2)-startpos(2), newPos(3)-startpos(3)];
    movingVec = movingVec / sqrt(sum(movingVec.^2)); % 单位化

    % 沿路径逐步检测碰撞
    for R = 0:0.5:sqrt(sum((n-newPos).^2))%%?
        posCheck = startpos + R .* movingVec;

        % 检测当前点是否在球形障碍物内
        if isPointInCollision(ceil(posCheck), circleCenter, r) || isPointInCollision(floor(posCheck), circleCenter, r)
            feasible = false;
            break;
        end
    end

    % 检测终点是否在球形障碍物内
    if isPointInCollision(newPos, circleCenter, r)
        feasible = false;
    end
end

%% 辅助函数：检测点是否在球形障碍物内
function collision = isPointInCollision(point, circleCenter, r)
    collision = false; % 默认无碰撞
    for row = 1:length(circleCenter(:, 1))
        if sqrt(sum((circleCenter(row, :) - point).^2)) <= r(row)
            collision = true; % 点在障碍物内
            break;
        end
    end
end