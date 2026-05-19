function new_centers = transform_spheres_to_base_frame(original_centers)
    % 坐标变换：将世界坐标系下的小球坐标变换到新的基座坐标系下

    R = [0 -1 0;
         1  0 0;
         0  0 1];  % 逆时针旋转90度
    T = [0; 1350; 0];  % 平移1350mm

    new_centers = zeros(size(original_centers));
    for i = 1:size(original_centers, 1)
        p_world = original_centers(i, :)';
        p_newbase = R' * (p_world - T);
        new_centers(i, :) = p_newbase';
    end
end

