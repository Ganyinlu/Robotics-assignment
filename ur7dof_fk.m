function pose_end = ur7dof_fk(th1, th2, th3, th4,d1, th5, th6)
% ur7dof_fk: 计算7自由度机械臂的前向运动学
% 输入: th1, d1, th2, th3, th4, th5, th6 - 关节角度和位移
% 输出: pose_end - 末端位姿 [x; y; z; yaw; pitch; roll]

global Link

% 初始化机械臂的DH参数
Build_Kinova_7dof;

% 设置关节角度和位移
Link(2).th = th1 * pi / 180;  % 关节1角度
Link(6).dz = d1;              % 关节2位移
Link(3).th = th2 * pi / 180;  % 关节3角度
Link(4).th = th3 * pi / 180;  % 关节4角度
Link(5).th = th4 * pi / 180;  % 关节5角度
Link(7).th = th5 * pi / 180;  % 关节6角度
Link(8).th = th6 * pi / 180;  % 关节7角度

% 计算每个连杆的变换矩阵
for i = 1:8
    Matrix_DH_Ln(i);
end

% 计算每个连杆的位姿
for i = 2:8
    Link(i).A = Link(i-1).A * Link(i).A;
    Link(i).p = Link(i).A(:, 4);  % 连杆的位置
    Link(i).R = Link(i).A(1:3, 1:3);  % 连杆的旋转矩阵
end

% 计算末端位置
%eul = rotm2eul(Link(8).R, 'ZYX');  % ZYX欧拉角 [yaw, pitch, roll]
pose_end = Link(8).p(1:3);  % 末端位姿 [x; y; z; 

end