function RoboDK_moveRobot_UR15(q)
% Manda las articulaciones q [grados] a RoboDK sin esperar a que termine el movimiento.
%  - Simulación: setJoints (instantáneo). Simulink marca el ritmo en tiempo real (pacing).
%  - Envía como máximo ~50 veces por segundo para no saturar la conexión.
%  - Robot real (setRunMode(6)): cambia setJoints por MoveJ.

persistent t_ult
if any(~isfinite(q))
    error('q no es finito (NaN/Inf): revisa el control / Jacobiano. q = %s', mat2str(q, 4));
end
if isempty(t_ult)
    t_ult = tic;
elseif toc(t_ult) < 0.02
    return
end
t_ult = tic;

for intento = 1:2
    try
        robot = RoboDK_getRobot_UR15(intento > 1);   % 2o intento: reconecta
        robot.setJoints(q);
        return
    catch err
        if intento == 2, rethrow(err); end
        warning('RoboDK: se perdió la conexión (%s). Reconectando...', err.message);
    end
end
