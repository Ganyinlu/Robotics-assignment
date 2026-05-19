% function h=distanceCost3(a,b)         %% distanceCost.m
% 	h = sqrt(sum((a-b).^2, 2));
% end
function h = distanceCost(a, b)
% 计算两个点之间的欧几里得距离
% 输入: a, b - 两个点的坐标 [x; y; z]
% 输出: h - 距离
    h = sqrt((a(1) - b(1))^2 + (a(2) - b(2))^2 + (a(3) - b(3))^2);
   
end

