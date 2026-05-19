function dq = dampedLeastSquares(J, error, lambda)
    % J: 雅可比矩阵
    % error: 末端位置误差
    % lambda: 阻尼因子
    dq = J' / (J * J' + lambda^2 * eye(size(J, 1))) * error;
end