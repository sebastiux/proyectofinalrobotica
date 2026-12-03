function T = cd_UR15(q)
% Cinemática directa numérica del UR15 (DH estándar). q en rad. T = pose 4x4 de la brida [m]
a     = [0, -0.6475, -0.5164, 0, 0, 0];
d     = [0.2186, 0, 0, 0.1824, 0.1361, 0.1434];
alpha = [pi/2, 0, 0, pi/2, -pi/2, 0];
T = eye(4);
for i = 1:6
    ct = cos(q(i)); st = sin(q(i)); ca = cos(alpha(i)); sa = sin(alpha(i));
    T = T * [ct, -st*ca,  st*sa, a(i)*ct;
             st,  ct*ca, -ct*sa, a(i)*st;
             0,   sa,     ca,    d(i);
             0,   0,      0,     1];
end
