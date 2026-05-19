% function isSingular = checkSingularity(J)
%     % 计算雅可比矩阵
% 
%     % 计算行列式
%     detJ = det(J(1:3, 1:3)); % 仅考虑位置部分（3x3）
%     disp(['行列式: ', num2str(detJ)]);
%     % 判断是否接近奇异点
%     isSingular = abs(detJ) < 1e-6; % 阈值可以根据实际情况调整
% end
function isSingular = checkSingularity(J)
rank_J = rank(J);
isSingular = (rank_J < 6);
end