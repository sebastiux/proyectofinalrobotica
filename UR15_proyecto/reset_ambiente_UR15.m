%% reset_ambiente_UR15.m - Deja el ambiente como al inicio
% Úsalo antes de cada demo o cuando algo quedó a medias (Stop, Ctrl+C, error, fruta pegada).
% También saca las frutas del bote de basura.
%  1) Detiene la simulación de Simulink si está corriendo
%  2) Borra estados guardados (conexión a RoboDK, escena, comando de voz pendiente)
%  3) Frutas y botella de regreso a la mesa, pinza abierta
%  4) Robot a HOME (misma condición inicial del Integrator de Simulink)
mdl = 'Cntr_Cin_UR15_RoboDk';

%% 1) Simulink
if bdIsLoaded(mdl) && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    set_param(mdl, 'SimulationCommand', 'stop');
    pause(1);
end

%% 2) Estados persistentes
clear RoboDK_getRobot_UR15 RoboDK_escena_UR15 RoboDK_moveRobot_UR15 leer_comando_voz

%% 3) Escena
RDK = Robolink;
for nombre = ["Platano", "Manzana", "Naranja", "Vodka", "Escritorio", "Humano", "Bote de basura", "Pinza cuerpo"]
    it = RDK.Item(char(nombre));
    if it.Valid() == 0
        error('Falta "%s" en RoboDK: corre crear_escenario_UR15 primero', nombre);
    end
end
RoboDK_escena_UR15(-1, 1);

%% 4) Robot a HOME
robot = RoboDK_getRobot_UR15();
robot.MoveJ([0, -90, -90, -90, 90, 180]);
disp('Ambiente reiniciado.');
