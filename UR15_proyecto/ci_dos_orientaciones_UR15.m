%% ci_dos_orientaciones_UR15.m - CI geométrica del UR15 con 2 matrices de rotación R
% Mismo punto, dos orientaciones distintas de la herramienta:
%   R1: pinza hacia abajo                     (tomar / dejar piezas)
%   R2: pinza inclinada 45° hacia la mano       (entregarle la fruta en la mano)
% Para cada una: CI -> verificación con CD -> mueve el robot en RoboDK
clc

p  = [0.60, 0.10, 0.45];   % punto deseado de la brida [m] (lejos de singularidades con R1 y R2)

R1 = [0 1  0;              % n = (0,1,0)
      1 0  0;              % o = (1,0,0)
      0 0 -1];             % a = (0,0,-1)  -> hacia abajo
c45 = sqrt(2)/2;
R2 = [-c45 0  c45;         % n = (-0.71,0,-0.71)
        0  1   0;          % o = (0,1,0)
      -c45 0 -c45];        % a = (0.71,0,-0.71) -> inclinada 45° hacia la mano (+x, abajo)

robot = RoboDK_getRobot_UR15();
R = {R1, R2};
for k = 1:2
    q = ci_UR15(R{k}, p);
    T = cd_UR15(q);
    fprintf('\nOrientación R%d\n', k);
    fprintf('  q [deg]      = [%s]\n', sprintf('%8.2f', rad2deg(q)));
    fprintf('  error posición    = %.2e m\n', norm(T(1:3,4).' - p));
    fprintf('  error orientación = %.2e\n',   norm(T(1:3,1:3) - R{k}, 'fro'));
    robot.MoveJ(rad2deg(q.'));
    pause(2);
end
