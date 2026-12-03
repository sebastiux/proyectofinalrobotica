%% crear_escenario_UR15.m - Arma la estación completa en RoboDK con los modelos de Sketchfab
% Pedestal + UR15 con pinza + escritorio + persona + plátano, manzana, naranja + botella de vodka + bote
% Cada modelo viene dividido en piezas de color (modelos/partes.json) porque RoboDK no muestra las texturas
% Requisito: RoboDK abierto con el UR15 cargado. Se puede correr varias veces.
% Créditos de los modelos: modelos/CREDITOS.txt
clc
here = fileparts(mfilename('fullpath'));
mod  = fullfile(here, 'modelos');
if contains(lower(here), '.zip') || ~isfile(fullfile(mod, 'partes.json'))
    error(['Estás corriendo el script desde dentro del .zip (carpeta temporal).\n' ...
           'Clic derecho al zip -> Extraer todo, y abre crear_escenario_UR15.m desde la carpeta extraída.']);
end
RDK  = Robolink;
P    = jsondecode(fileread(fullfile(mod, 'partes.json')));   % piezas de color de cada modelo

%% Robot y su base (la cubierta del escritorio está a 750 mm, igual que el pedestal)
robot = RDK.Item('UR15', RDK.ITEM_TYPE_ROBOT);
if robot.Valid() == 0
    error('No encuentro el UR15: cárgalo primero en RoboDK');
end
base = RDK.Item('UR15 Base');

%% Limpia lo anterior (también objetos de versiones previas)
viejos = {'Mesa', 'Escritorio', 'Pedestal', 'scifi_table_v2_reflective', 'Cubo rojo', 'Cubo verde', 'Cubo azul', ...
          'Platano', 'Manzana', 'Naranja', 'Tallo', 'Vodka', 'Vodka etiqueta', 'Vodka tapa', ...
          'Pinza cuerpo', 'Dedo +y', 'Dedo -y', 'Humano', 'Humano piel', 'Humano ropa', 'Humano pantalon', ...
          'Humano zapatos', 'Humano abrigo', 'Humano botas', 'Humano gorro', 'Humano barba', ...
          'Humano bufanda', 'Bote de basura'};
for i = 1:numel(viejos)
    for intento = 1:5                       % borra duplicados si los hay
        it = RDK.Item(viejos{i});
        if it.Valid() == 0, break; end
        it.Delete();
    end
end

%% Robot sobre el pedestal
base.setPose(transl(0, 0, 750));
agregar(RDK, fullfile(here, 'pedestal.stl'), 0, 'Pedestal', eye(4), [0.30 0.30 0.30 1]);

%% Pinza: herramienta 'Pinza' en la brida (TCP = brida) con cuerpo y dedos visibles
pinza = RDK.Item('Pinza', RDK.ITEM_TYPE_TOOL);
if pinza.Valid() == 0
    pinza = robot.AddTool(eye(4), 'Pinza');
end
agregar(RDK, fullfile(mod, 'pinza_cuerpo.stl'), pinza, 'Pinza cuerpo', eye(4), [0.20 0.20 0.22 1]);
agregar(RDK, fullfile(mod, 'pinza_dedo.stl'),   pinza, 'Dedo +y', transl(0,  61, 0),          [0.65 0.65 0.68 1]);
agregar(RDK, fullfile(mod, 'pinza_dedo.stl'),   pinza, 'Dedo -y', transl(0, -61, 0)*rotz(pi), [0.65 0.65 0.68 1]);

%% Objetos fijos: ya vienen colocados en coordenadas de la estación
modelo_color(RDK, mod, P.escritorio, 0, 'Escritorio',     eye(4));
modelo_color(RDK, mod, P.humano,     0, 'Humano',         eye(4));
modelo_color(RDK, mod, P.bote,       0, 'Bote de basura', transl(40, 1620, 0));   % junto al robot, del lado de la persona

%% Objetos que mueve el robot (origen en su base, respecto a la base del robot) [mm]
modelo_color(RDK, mod, P.platano, base, 'Platano', transl(700, -60, 0));
modelo_color(RDK, mod, P.manzana, base, 'Manzana', transl(850, -60, 0));
modelo_color(RDK, mod, P.naranja, base, 'Naranja', transl(1000, -60, 0));
modelo_color(RDK, mod, P.vodka,   base, 'Vodka',   transl(680, 120, 0));

%% Robot a HOME (misma condición inicial del Integrator de Simulink)
robot.MoveJ([0, -90, -90, -90, 90, 180]);
disp('Escenario listo. Créditos de los modelos en modelos/CREDITOS.txt');

%% ---------- funciones locales ----------
function principal = modelo_color(RDK, carpeta, partes, padre, nombre, pose)
% Carga un modelo dividido en piezas de color: la primera pieza es el objeto principal
% (se llama 'nombre' y es la que se mueve); las demás cuelgan de ella y la siguen.
principal = agregar(RDK, fullfile(carpeta, partes(1).archivo), padre, nombre, pose, partes(1).color(:).');
for i = 2:numel(partes)
    agregar(RDK, fullfile(carpeta, partes(i).archivo), principal, sprintf('%s %d', nombre, i), ...
            eye(4), partes(i).color(:).');
end
end

function it = agregar(RDK, archivo, padre, nombre, pose, color)
if ~isfile(archivo)
    error('No encuentro %s (¿descomprimiste la carpeta completa?)', archivo);
end
if isequal(padre, 0)
    it = RDK.AddFile(archivo);
else
    it = RDK.AddFile(archivo, padre);
end
if it.Valid() == 0
    error('RoboDK no pudo abrir %s', archivo);
end
it.setName(nombre);
it.setPose(pose);
if ~isempty(color), it.setColor(color); end
end
