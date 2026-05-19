function [joint_trajectory] = ik(Tpos, initial_joints)
    global Link
    
    ToDeg = 180/pi;
    ToRad = pi/180;
    learning_rate = 0.5;
    
    % 关节初始化
    th = initial_joints;
    num = 1;
    max_iterations = 1000;
    
  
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

  

    
    %% 更新关节角度
    th(1) = th(1) + learning_rate * dth(1) * ToDeg;
    th(2) = th(2) + learning_rate * dth(2) * ToDeg;
    th(3) = th(3) + learning_rate * dth(3) * ToDeg; 
    th(4) = th(4) + learning_rate * dth(4) * ToDeg;
    th(5) = th(5) + learning_rate * dth(5);
    th(6) = th(6) + learning_rate * dth(6) * ToDeg;
    th(7) = th(7) + learning_rate * dth(7) * ToDeg;



    if th(5)<10
        th(5)=10;
    end
    if th(5) > 800
        th(5) = 800;
    end
   % 将角度归一化到 [-180°, 180°]
th(1) = wrapTo180(th(1));
th(2) = wrapTo180(th(2));
th(3) = wrapTo180(th(3));
th(4) = wrapTo180(th(4));
th(6) = wrapTo180(th(6));
th(7) = wrapTo180(th(7));
  

   
   end

   joint_trajectory =th;
end   


function normalized_angle = wrapTo180(angle)
    % 将角度归一化到 [-180°, 180°]
    normalized_angle = mod(angle + 180, 360) - 180;
end

