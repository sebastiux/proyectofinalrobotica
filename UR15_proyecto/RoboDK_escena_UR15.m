function fm = RoboDK_escena_UR15(estado, fruta)
% Controla la escena en RoboDK: pinza (dedos), frutas, botella, entrega en la mano y bote de basura.
% Se puede llamar en cada paso: solo actúa cuando cambia 'estado'.
%   estado: -1 reinicia la escena  | 0 en espera (consulta)
%            1 inicia entrega (reabastece la fruta, abre pinza)
%            2 agarra la fruta      | 3 la deja en la mano del humano
%            4 la tira al bote (fruta o botella) | 5 inicia ciclo de basura (abre pinza)
%   fruta : objeto -> 1 plátano | 2 manzana | 3 naranja | 4 botella de vodka
%   fm    : objeto que el humano tiene en la mano (0 = ninguno)

persistent prev en_mano ubic
if isempty(prev), prev = 0; en_mano = 0; ubic = [0 0 0 0]; end
fm = en_mano;
if estado == prev && estado ~= -1, return; end
prev = estado;
if estado == 0, return; end

% ---- Datos de la escena [mm, respecto a 'UR15 Base'] ----
nombres = {'Platano', 'Manzana', 'Naranja', 'Vodka'};
mesa    = [700 -60; 850 -60; 1000 -60; 680 120];  % posición (x, y) de cada objeto en el escritorio
apert   = [22, 40, 37, 14];               % media apertura de la pinza al cerrar sobre cada objeto
alto    = [24, 38, 37, 255];              % altura del punto de agarre de cada objeto (= cF del Simulink)
Lg      = 130;                            % brida -> centro de agarre de la pinza
ABIERTA = 55;                             % media apertura con la pinza abierta
mano    = transl(750, 357, 299);          % objeto apoyado en la palma de la persona
lado    = [1050 300; 1150 200; 1050 100; 1150 0];   % donde la persona deja el objeto anterior
bote    = [70 720; 130 780; 140 710; 60 790];         % dónde cae cada objeto dentro del bote

robot = RoboDK_getRobot_UR15();
RDK   = robot.link;
base  = RDK.Item('UR15 Base');
pinza = RDK.Item('Pinza', RDK.ITEM_TYPE_TOOL);

switch estado
    case -1                                            % reinicio completo
        for i = 1:4
            f = RDK.Item(nombres{i});
            if f.Valid()
                f.setParentStatic(base);
                f.setPose(transl(mesa(i,1), mesa(i,2), 0));
            end
        end
        mover_dedos(RDK, ABIERTA);
        en_mano = 0;  ubic = [0 0 0 0];  prev = 0;
        leer_comando_voz(true);                        % descarta comandos viejos

    case 1                                             % empieza una entrega
        if en_mano > 0 && en_mano ~= fruta             % el humano deja la fruta anterior en la mesa
            f = RDK.Item(nombres{en_mano});
            f.setPose(transl(lado(en_mano,1), lado(en_mano,2), 0));
            ubic(en_mano) = 2;  en_mano = 0;
        end
        if ubic(fruta) ~= 0                            % reabastece la fruta pedida
            f = RDK.Item(nombres{fruta});
            f.setPose(transl(mesa(fruta,1), mesa(fruta,2), 0));
            ubic(fruta) = 0;
            if en_mano == fruta, en_mano = 0; end
        end
        mover_dedos(RDK, ABIERTA);

    case 5                                             % empieza el ciclo de basura
        mover_dedos(RDK, ABIERTA);

    case 2                                             % agarra (de la mesa o de la mano)
        mover_dedos(RDK, apert(fruta));
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(pinza);                      % se cuelga de la pinza conservando su giro
        T = f.Pose();                                  % pose respecto a la brida
        T(1:3,4) = [0; 0; Lg + alto(fruta)];           % centrado entre los dedos, sin importar el retraso
        f.setPose(T);
        if en_mano == fruta, en_mano = 0; end

    case 3                                             % entrega en la mano
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(base);
        f.setPose(mano);                               % queda apoyada en la palma
        mover_dedos(RDK, ABIERTA);
        en_mano = fruta;  ubic(fruta) = 1;

    case 4                                             % la tira al bote
        f = RDK.Item(nombres{fruta});
        f.setParentStatic(base);
        f.setPose(transl(bote(fruta,1), bote(fruta,2), -720) * rotz(0.7*fruta));   % cae al fondo
        mover_dedos(RDK, ABIERTA);
        ubic(fruta) = 3;
end
fm = en_mano;
end

function mover_dedos(RDK, g)
% Coloca los dedos a +-g mm del centro (marco de la brida, se abren en y)
d1 = RDK.Item('Dedo +y');
d2 = RDK.Item('Dedo -y');
if d1.Valid(), d1.setPose(transl(0,  g + 6, 0)); end
if d2.Valid(), d2.setPose(transl(0, -(g + 6), 0) * rotz(pi)); end
end
