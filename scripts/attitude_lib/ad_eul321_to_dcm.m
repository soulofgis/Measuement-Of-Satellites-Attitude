function C = ad_eul321_to_dcm(eul)
%AD_EUL321_TO_DCM Body-to-reference DCM from [roll; pitch; yaw].
% 输入 eul = [roll; pitch; yaw]，单位为 rad。
% 输出 C 表示从本体系到参考系的方向余弦矩阵。
%
% 旋转顺序为 3-2-1，因此组合矩阵为 Rz(yaw) * Ry(pitch) * Rx(roll)。

phi = eul(1);
theta = eul(2);
psi = eul(3);

% 分别构造绕 x/y/z 轴的基本旋转矩阵。
Rx = [1 0 0; 0 cos(phi) -sin(phi); 0 sin(phi) cos(phi)];
Ry = [cos(theta) 0 sin(theta); 0 1 0; -sin(theta) 0 cos(theta)];
Rz = [cos(psi) -sin(psi) 0; sin(psi) cos(psi) 0; 0 0 1];

C = Rz * Ry * Rx;
end
