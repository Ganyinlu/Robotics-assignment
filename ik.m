function [joint_trajectory] = ik(Tpos, initial_joints)
    global Link
    
    ToDeg = 180/pi;
    ToRad = pi/180;
    learning_rate = 0.5;
    
    % 关节初始化
    th = initial_joints;
    num = 1;
    max_iterations = 1000;
    
    % 记录关节轨迹
    joint_trajectory = [];
    a1_min = -178*ToRad; a1_max = 178*ToRad;
    a2_min = -178*ToRad; a2_max = 135*ToRad;
    a3_min = -168*ToRad; a3_max = 158*ToRad;
    a4_min = -178*ToRad; a4_max = 178*ToRad;
    a5_min = -178*ToRad; a5_max = 178*ToRad;
    a6_min = -360*ToRad; a6_max = 360*ToRad;
     z_min = 10; z_max = 800; % 伸缩关节范围
   while(1)
      % for 1:max_iterations
        % 计算当前机械臂末端位置 
        pose_end=ur7dof_fk(th(1), th(2), th(3), th(4), th(5), th(6), th(7));
        ex=pose_end(1);
        ey=pose_end(2);
        ez=pose_end(3);
        
        % 计算误差
        p_err = [Tpos(1) - ex; Tpos(2) - ey; Tpos(3) - ez];
        w_err = [0; 0; 0]; % 不考虑姿态误差
        Loss = norm(p_err) + norm(w_err);
        
  
        
        % 误差小于阈值时结束
        if Loss < 1e-5
        
            break;
        end
        
        %计算雅可比矩阵
        J = Jacobian7DoF_Ln(th(1), th(2), th(3), th(4), th(5), th(6), th(7));
        J_pinv = pinv(J);

        % 计算关节修正量
        dth = learning_rate * J_pinv * [p_err; w_err];

          th(1) = min(max(th(1) + dth(1) * ToDeg, a1_min * ToDeg), a1_max * ToDeg);
          th(2) = min(max(th(2) + dth(2) * ToDeg, a2_min * ToDeg), a2_max * ToDeg);
          th(3) = min(max(th(3) + dth(3) * ToDeg, a3_min * ToDeg), a3_max * ToDeg);
          th(4) = min(max(th(4) + dth(4) * ToDeg, a4_min * ToDeg), a4_max * ToDeg);
          th(5) = min(max(th(5) + dth(5), z_min),z_max);
          th(6) = min(max(th(6) + dth(6) * ToDeg, a5_min * ToDeg), a5_max * ToDeg);
          th(7) = min(max(th(7) + dth(7) * ToDeg, a6_min * ToDeg), a6_max * ToDeg); 
          x(num)=ex;
          y(num)=ey;
          z(num)=ez;
          num=num+1; 
  

    % % %  %% 计算雅可比矩阵
    % J = Jacobian7DoF_Ln(th(1), th(2), th(3), th(4), th(5), th(6), th(7));
    % 
    % %% 阻尼最小二乘法
    %  lambda = 0.02 ;
    %            % 阻尼因子
    % if checkSingularity(J)
    %   lambda = 0.1;
    %     % lambda = 0.08;% 如果接近奇异点，增大阻尼因子
    % end
    % dth = dampedLeastSquares(J, [p_err; w_err], lambda);
    % 
    % %% 更新关节角度
    % th(1) = th(1) + learning_rate * dth(1) * ToDeg;
    % th(2) = th(2) + learning_rate * dth(2) * ToDeg;
    % th(3) = th(3) + learning_rate * dth(3) * ToDeg; 
    % th(4) = th(4) + learning_rate * dth(4) * ToDeg;
    % th(5) = th(5) + learning_rate * dth(5);
    % th(6) = th(6) + learning_rate * dth(6) * ToDeg;
    % th(7) = th(7) + learning_rate * dth(7) * ToDeg;
    % 
    % %% 限制关节角度范围
    %   th(1) = min(max(th(1),a1_min * ToDeg), a1_max * ToDeg);
    %   th(2) = min(max(th(2),a2_min * ToDeg), a2_max * ToDeg);
    %   th(3) = min(max(th(3), a3_min * ToDeg), a3_max * ToDeg);
    %   th(4) = min(max(th(4),a4_min * ToDeg), a4_max * ToDeg);
    %   th(5) = min(max(th(5),z_min),z_max);
    %   th(6) = min(max(th(6),a5_min * ToDeg), a5_max * ToDeg);
    %   th(7) = min(max(th(7),a6_min * ToDeg), a6_max * ToDeg);
    % 
    % %% 记录轨迹
    % x(num) = ex;
    % y(num) = ey;
    % z(num) = ez;
    % num = num + 1;

   
   end

   joint_trajectory =th;
end   
