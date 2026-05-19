clc;
clear all;
close all;

global Link 
num=1;
learning_rate = 0.5;
ToDeg = 180/pi;
ToRad = pi/180;
 joint_limits = [
        -178, 178;
        -178, 135;   
        -168, 158; 
        -178, 178;   
        10, 800; 
        -178, 178; 
        -360, 360; 
    ];
 sphere_centers = load('sphere_centers.txt');
 for i = 1:size(sphere_centers, 1)
     Tpos = sphere_centers(i, :)';  % 获取当前目标位置
% 
% %输入起始六关节位置
th1 = 0;  % 关节 1 的初始角度（度）
th2 = 0;  % 关节 2 的初始角度（度）
th3 = 0;  % 关节 3 的初始长度
th4 = 0;  % 关节 4 的初始角度（度）
th5 = 109;  % 关节 5 的初始角度（伸缩关节）
th6 = 0;  % 关节 6 的初始角度（度）
th7 = 0;  % 关节 7 的初始角度（度）
th=[th1,th2,th3,th4,th5,th6,th7];
% 
% %% 绘制机械臂初始位姿及末端姿态
ur7dofdh(th1, th2, th3, th4, th5, th6, th7,1);
plot3(Tpos(1),Tpos(2),Tpos(3),'kX'); hold on;
 view(-21,12);
 pause; cla;
% 
% %%
 tic
% 
a1_min = -178*ToRad; a1_max = 178*ToRad;
a2_min = -178*ToRad; a2_max = 135*ToRad;
a3_min = -168*ToRad; a3_max = 158*ToRad;
a4_min = -178*ToRad; a4_max = 178*ToRad;
a5_min = -178*ToRad; a5_max = 178*ToRad;
a6_min = -360*ToRad; a6_max = 360*ToRad;
z_min = 109; z_max = 600; % 伸缩关节范围
while(1)
w_err=[0,0,0]';
    %% FK计算
    plot3(Tpos(1),Tpos(2),Tpos(3),'kX'); hold on;
  ur7dofdh(th(1), th(2), th(3), th(4), th(5), th(6), th(7),1);
    
 pose_end = ur7dof_fk(th(1), th(2), th(3), th(4), th(5), th(6), th(7));
    ex =pose_end(1) ; ey = pose_end(2); ez = pose_end(3);
    
    %% 误差计算
    p_err = [Tpos(1)-ex; Tpos(2)-ey; Tpos(3)-ez];
    if norm(p_err) < 1e-4
        break;
    end
    
    %% 雅可比计算
    J = Jacobian7DoF_Ln(th1, th2, th3, th4, th5, th6, th7);
    
    % %% 自适应DLS
    % [U,S,V] = svd(J);
    % sv = svd(J, 'econ');
    % lambda = 0.01;
    % if min(sv) < 0.01
    %     lambda = 0.1*(1-min(sv)/0.01);
    % end
    % J_dls = J'/(J*J' + lambda^2*eye(6));


    %% 优化版自适应DLS
sv = svd(J, 'econ');                  % 仅计算奇异值
lambda = 0.01 + 0.09*exp(-min(sv));   % 平滑过渡替代if判断

A = J*J' + lambda^2*eye(6);
if rcond(A) > 1e-8                    % 矩阵条件数检查
    J_dls = J' / A;                   % 优先使用矩阵除法
else
    J_dls = J' * pinv(A);             % 退化情况备用
end
    
    % %% 零空间优化
    % th= [th1;th2;th3;th4;th5;th6;th7]*ToRad;
    % null_space = (eye(7)-J_dls*J);
    % grad_H = zeros(7,1);
    % % 关节限位优化示例
    % for j=1:7
    %     if  j~=5 % 非伸缩关节
    %         mid = (joint_limits(j,1)+joint_limits(j,2))/2;
    %         grad_H(j) = (th(j)-mid);
    %     end
    % end
    
    %% 更新关节角度
   
   
    dth = J_dls*[p_err;w_err] ;%+ 0.1*null_space*grad_H;
    th = th+ learning_rate*dth;
    
    % 角度限幅
    th(1) = min(max(th(1) , a1_min * ToDeg), a1_max * ToDeg);
    th(2) = min(max(th(2) , a1_min * ToDeg), a1_max * ToDeg);
     th(3) = min(max(th(3) , a1_min * ToDeg), a1_max * ToDeg);
     th(4) = min(max(th(4) , a1_min * ToDeg), a1_max * ToDeg);
   th(5) = min(max(th(5), z_min),z_max);
    th(6) = min(max(th(6) , a1_min * ToDeg), a1_max * ToDeg);
    th(7) = min(max(th(7) , a1_min * ToDeg), a1_max * ToDeg);


  x(num)=ex;
   y(num)=ey;
    z(num)=ez;
    num=num+1;
end
plot3(x,y,z,'r.');grid on;
ur7dofdh(th(1), th(2), th(3), th(4), th(5), th(6), th(7),0);
 end