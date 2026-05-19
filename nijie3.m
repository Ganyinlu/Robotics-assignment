clc;
clear all;
close all;

global Link 
num=1;
learning_rate = 0.5;
ToDeg = 180/pi;
ToRad = pi/180;




sphere_centers = load('sphere_centers.txt');
for i = 1:size(sphere_centers, 1)
    Tpos = sphere_centers(i, :)';  % 获取当前目标位置
%
%输入起始六关节位置
th1 = 0;  % 关节 1 的初始角度（度）
th2 = 0;  % 关节 2 的初始角度（度）
th3 = 0;  % 关节 3 的初始长度（伸缩关节）
th4 = 0;  % 关节 4 的初始角度（度）
th5 = 109;  % 关节 5 的初始角度（度）
th6 = 0;  % 关节 6 的初始角度（度）
th7 = 0;  % 关节 7 的初始角度（度）

%% 绘制机械臂初始位姿及末端姿态
ur7dofdh(th1, th2, th3, th4, th5, th6, th7,0);
plot3(Tpos(1),Tpos(2),Tpos(3),'kX'); hold on;
view(-21,12);
pause; cla;

%%
tic

a1_min = -178*ToRad; a1_max = 178*ToRad;
a2_min = -178*ToRad; a2_max = 135*ToRad;
a3_min = -168*ToRad; a3_max = 158*ToRad;
a4_min = -178*ToRad; a4_max = 178*ToRad;
a5_min = -178*ToRad; a5_max = 178*ToRad;
% a5_min = -360*ToRad; a5_max = 360*ToRad;
a6_min = -360*ToRad; a6_max = 360*ToRad;
z_min = 10; z_max = 800; % 伸缩关节范围

while (1)
    %% FK计算并绘制机器人，及目标点
    plot3(Tpos(1),Tpos(2),Tpos(3),'kX'); hold on;
   ur7dofdh(th1, th2, th3, th4, th5, th6, th7,1);
    
    %获取机械臂末端当前位置
    ex=Link(8).p(1);
    ey=Link(8).p(2);
    ez=Link(8).p(3);
    disp('ex = '); disp(ex);
     disp('ey = '); disp(ey);
   disp('ez = '); disp(ez);
     
    %% 计算误差
    p_err =[Tpos(1)-ex, Tpos(2)-ey, Tpos(3)-ez]' ;%计算位置误差
    w_err=[0,0,0]'; % 3DoF不考虑姿态误差，这里姿态误差置零
    Loss = norm(p_err) + norm(w_err);  %误差评价
    
    %% 小于期望误差则结束迭代
    %% 动态学习率调整
    % if Loss > 100
    %     learning_rate = 1.0; % 误差较大时，使用较大的学习率
    % elseif Loss > 60
    %     learning_rate = 0.85; % 中等误差时，使用中等学习率
    % elseif Loss > 20
    %     learning_rate = 0.6; % 较小误差时，使用较小的学习率
    % else
    %     learning_rate = 0.1; % 接近目标时，使用更小的学习率
    % end
    
    %% 小于期望误差则结束迭代
    if Loss<1e-5
        break;
    end
    
    %否则计算雅可比矩阵并计算角度修正量
    J = Jacobian7DoF_Ln(th1, th2, th3, th4, th5, th6, th7);    %计算雅可比矩阵
  
    if checkSingularity(J)
        disp('奇异性');
    end
    % 计算伪逆矩阵
    J_pinv = pinv(J);
    
    % 计算修正量，此处单位为弧度
    dth = learning_rate * J_pinv * [p_err; w_err];
    
    % % 更新关节角度
    % th1=th1+dth(1)*ToDeg;
    % th2=th2+dth(2)*ToDeg;
    % th3=th3+dth(3)*ToDeg;  % 伸缩关节直接加长度变化
    % % if th3 > 100
    % %     th3 = 100;
    % % end
    % th4=th4+dth(4)*ToDeg;
    % th5=th5+dth(5);
    if th5<10
        th5=10;
    end
    if th5 > 800
        th5 = 800;
    end
    % th6=th6+dth(6)*ToDeg;
    % th7=th7+dth(7)*ToDeg;

 % th1 = th1 + learning_rate * dq(1) * ToDeg;
 %    th2 = th2 + learning_rate * dq(2) * ToDeg;
 %    th3 = th3 + learning_rate * dq(3) * ToDeg; 
 %    th4 = th4 + learning_rate * dq(4) * ToDeg;
 %    th5 = th5 + learning_rate * dq(5);
 %    th6 = th6 + learning_rate * dq(6) * ToDeg;
 %    th7 = th7 + learning_rate * dq(7) * ToDeg;
  th1 = min(max(th1 + dth(1) * ToDeg, a1_min * ToDeg), a1_max * ToDeg);
  th2 = min(max(th2 + dth(2) * ToDeg, a2_min * ToDeg), a2_max * ToDeg);
  th3 = min(max(th3 + dth(3) * ToDeg, a3_min * ToDeg), a3_max * ToDeg);
  th4 = min(max(th4 + dth(4) * ToDeg, a4_min * ToDeg), a4_max * ToDeg);
  %th5 = min(max(th5 + dth(5), z_min),z_max);
  th5=th5+dth(5);
  th6 = min(max(th6 + dth(6) * ToDeg, a5_min * ToDeg), a5_max * ToDeg);
  th7 = min(max(th7 + dth(7) * ToDeg, a6_min * ToDeg), a6_max * ToDeg); 
th = [th1, th2, th3, th4, th5, th6, th7];
disp(th);



    x(num)=ex;
    y(num)=ey;
    z(num)=ez;
    num=num+1;
    plot3(x,y,z,'r.');grid on;
    hold on;    
end
toc
%%再次绘制机器人保持图像
plot3(x,y,z,'r.');grid on;
ur7dofdh(th1, th2, th3, th4, th5, th6, th7,0);
th = [th1, th2, th3, th4, th5, th6, th7];
disp(th);
plot3(Tpos(1),Tpos(2),Tpos(3),'kX'); hold on;
end








