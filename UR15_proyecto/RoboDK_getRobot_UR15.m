function robot_item = RoboDK_getRobot_UR15(reset)
% reset = true -> fuerza una conexión nueva con RoboDK

persistent RDK
persistent robot

if nargin < 1, reset = false; end

if reset || isempty(robot) || robot.Valid() == 0
    RDK = [];  robot = [];   % suelta la conexión vieja (si quedó colgada)
    RDK = Robolink();
    RDK.setRunMode(1);  %SIMULACION
    %RDK.setRunMode(6); %REAL

    robot = RDK.Item('UR15', RDK.ITEM_TYPE_ROBOT);
    if robot.Valid() == 0
        % El nombre en el árbol de la estación no es 'UR15' -> elegir manualmente
        robot = RDK.ItemUserPick('Selecciona el UR15', RDK.ITEM_TYPE_ROBOT);
    end
    if robot.Valid() == 0
        error('No robot selected or available');
    end
    fprintf('Robot selected: %s\n', robot.Name());
end

robot_item = robot;
