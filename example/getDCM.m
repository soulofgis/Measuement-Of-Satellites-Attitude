function Cbo = getDCM(Eul)
Cbo = zeros(3,3);
a1 = Eul(1);
a2 = Eul(2);
a3 = Eul(3);
Cbo=[cos(a1)*cos(a2),sin(a1)*cos(a2),-sin(a2);
    -sin(a1)*cos(a3)+cos(a1)*sin(a2)*sin(a3),cos(a1)*cos(a3)+sin(a1)*sin(a2)*sin(a3),cos(a2)*sin(a3);
    sin(a1)*sin(a3)+cos(a1)*sin(a2)*cos(a3),-cos(a1)*sin(a3)+sin(a1)*sin(a2)*cos(a3),cos(a2)*cos(a3)];
