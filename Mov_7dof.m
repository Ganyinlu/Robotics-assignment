% close all;
% clear;
% 
% figure; 
% 
% d1=109;
% th1=0;
% th2=0;
% th3=0;
% th4=0;
% th5=0;
% th6=0;
% stp=5;
% dtime=0.02;
% ur7dofdh(th1,th2,th3,th4,d1,th5,th6,0); 
% initial_poseend=ur7dof_fk(th1,th2,th3,th4,d1,th5,th6);
% disp('初始位置：');
% disp(initial_poseend);
% 
% pause;hold off;
% 
% % 初始化记录变量
% num = 1;
% xout = [];
% t = [];
% 
% for i = 1:20
%     figure(1);   
%     ur7dofdh(th1,th2, th3, th4, d1, th5, th6, 0);
% 
%     % 计算雅可比矩阵
%     J = Jacobian7DoF_Ln(th1, th2, th3, th4, d1, th5, th6); 
% 
%     %使用 SVD 分析雅可比矩阵
%     [U, S, V] = svd(J);
%     singular_values = diag(S);
%     min_singular_value = min(singular_values);
%     %fprintf('最小奇异值: %2.4f\n', min_singular_value);
%    % fprintf('z= %2.4f ',z);
%     % 记录最小奇异值
%     xout(num) = min_singular_value;
%     t(num) = i;
%     num = num + 1;
% 
%     % zout(num) = z;
%     % t(num) = i;
%     % num = num + 1;
% 
%     % 期望末端速度
%     dD = [0; 0; 10; 0; 0; 0];%跟数值解不一样，数值解的误差是迭代更新的
% 
%     % 使用伪逆求解关节速度
%     dth = pinv(J) * dD;
% 
%     % 更新关节角度
%     th1 = th1 + dth(1) / pi * 180;
%     th2 = th2 + dth(2) / pi * 180;
%     th3 = th3 + dth(3) / pi * 180;
%     th4 = th4 + dth(4) / pi * 180;
%     d1 = d1 + dth(5);
%     th5 = th5 + dth(6) / pi * 180;
%     th6 = th6 + dth(7) / pi * 180;
% 
%     % 绘制奇异值变化
%     figure(3);
%     axis([0, num, 0, max(xout) + 1]);
%     plot(t, xout, 'r-O'); hold on;
% end
% final=ur7dof_fk(th1,th2,th3,th4,d1,th5,th6);
% disp('末端位置：');
% disp(final);


close all;
clear;

figure; 

d1=109;
th1=90;
th2=60;
th3=60;
th4=0;
th5=0;
th6=0;
stp=5;
dtime=0.02;
ur7dofdh(th1,th2,th3,th4,d1,th5,th6,0); 
initial_poseend = ur7dof_fk(th1,th2,th3,th4,d1,th5,th6);
disp('初始位置：');
disp(initial_poseend);

pause; hold off;

% 初始化记录变量
num = 1;
xout = [];
t = [];
errors = [];

for i = 1:20
    figure(1);   
    ur7dofdh(th1, th2, th3, th4, d1, th5, th6, 0);

    % 计算雅可比矩阵
    J = Jacobian7DoF_Ln(th1, th2, th3, th4, d1, th5, th6); 

    % 使用 SVD 分析雅可比矩阵
    [U, S, V] = svd(J);
    singular_values = diag(S);
    min_singular_value = min(singular_values);
    
    % 记录最小奇异值
    xout(num) = min_singular_value;
    t(num) = i;

    % 期望末端速度
    dD = [0; 10; 0; 0; 0; 0];

    % 使用伪逆求解关节速度
    dth = pinv(J) * dD;

    % 更新关节角度
    th1 = th1 + dth(1) / pi * 180;
    th2 = th2 + dth(2) / pi * 180;
    th3 = th3 + dth(3) / pi * 180;
    th4 = th4 + dth(4) / pi * 180;
    d1 = d1 + dth(5);
    th5 = th5 + dth(6) / pi * 180;
    th6 = th6 + dth(7) / pi * 180;

    % 计算当前末端位置
    current_poseend = ur7dof_fk(th1, th2, th3, th4, d1, th5, th6);

    % 计算误差（末端位置相对于初始位置的欧几里得距离）
    error = norm(current_poseend -  initial_poseend);
    errors(num) = error;
    
    num = num + 1;

   
end

% 绘制误差变化曲线
figure(4);
plot(t, errors, 'b-o', 'LineWidth', 1.5);
xlabel('时间步');
ylabel('位置误差');
title('末端位置误差随时间变化');
grid on;

final = ur7dof_fk(th1, th2, th3, th4, d1, th5, th6);
disp('末端位置：');
disp(final);
