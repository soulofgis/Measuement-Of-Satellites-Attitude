function S = ad_skew(v)
%AD_SKEW Return the cross-product matrix [v]x.
% 对任意向量 w，有 ad_skew(v) * w = cross(v, w)。
% 该矩阵用于误差状态滤波中的 F = I - [omega]x * dt。

v = v(:);
S = [0, -v(3), v(2);
     v(3), 0, -v(1);
     -v(2), v(1), 0];
end
