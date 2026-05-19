function ur7dof3(th1, th2, th3, th4, d1, th5, th6, fcla)
    global pose_end
    global Link
    global T_BASE_FINAL  % 添加基座变换全局变量

    Build_Kinova_7dof;
    radius = 25;
    len = 60;
    joint_col = 0;

    plot3(0,0,0,'ro'); 

    Link(2).th = th1 * pi / 180;
    Link(3).th = th2 * pi / 180;
    Link(4).th = th3 * pi / 180;
    Link(6).dz = d1;
    Link(5).th = th4 * pi / 180;
    Link(7).th = th5 * pi / 180;
    Link(8).th = th6 * pi / 180;

    % 添加：基座变换赋值
    % if isempty(T_BASE_FINAL)
    %     T_BASE_FINAL = eye(3,4);
    % end

    % 假设外部已设置 global T_BASE_FINAL
assert(~isempty(T_BASE_FINAL), '请先设置 T_BASE_FINAL，例如设置为旋转+平移后的变换矩阵');


    Link(1).A = [T_BASE_FINAL; 0 0 0 1];   % 补成4x4
    Link(1).p = T_BASE_FINAL(:,4);
    Link(1).n = T_BASE_FINAL(:,1);
    Link(1).o = T_BASE_FINAL(:,2);
    Link(1).a = T_BASE_FINAL(:,3);
    Link(1).R = T_BASE_FINAL(:,1:3);

    % 计算正运动学
    for i = 1:8
        Matrix_DH_Ln(i);
    end

    for i = 2:8
        Link(i).A = Link(i-1).A * Link(i).A;
        Link(i).p = Link(i).A(1:3,4);
        Link(i).n = Link(i).A(1:3,1);
        Link(i).o = Link(i).A(1:3,2);
        Link(i).a = Link(i).A(1:3,3);
        Link(i).R = [Link(i).n, Link(i).o, Link(i).a];

        Connect3D(Link(i-1).p, Link(i).p, 'b', 2); hold on;
        plot3(Link(i).p(1), Link(i).p(2), Link(i).p(3), 'rx'); hold on;
        if i <= 8
            DrawCylinder(Link(i-1).p, Link(i-1).R * Link(i).az, radius, len, joint_col); hold on;
        end
    end

    % 末端位姿
    eul = rotm2eul(Link(8).R, 'ZYX');
    pose_end = [Link(8).p(1:3); eul(:)];

    axis([-3000, 2900, -3000, 2900, -3000, 3000]);
    xlabel('x'); ylabel('y'); zlabel('z');
    grid on;
    drawnow;

    if fcla
        cla;
    end
end


