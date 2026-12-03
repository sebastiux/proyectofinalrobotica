%% entrega_CI_UR15.m - Comandos de voz con Cinemática Inversa geométrica
% - CI geométrica (ci_UR15.m) con 2 orientaciones de la herramienta:
%     R1: pinza hacia abajo                        -> tomar la fruta, basura, vodka
%     R2: pinza inclinada 45° hacia la mano (+x)  -> entregar la fruta en su mano
% - Planificación de trayectorias (elige con 'metodo'):
%     1 = Polinomio quíntico en espacio articular (pos., vel. y acel. cero en cada punto)
%     2 = Perfil trapezoidal LSPB: línea recta cartesiana cuando la orientación no cambia
%         (CI en cada paso, como un MoveL) y articular cuando cambia de R1 a R2
% - Comandos (HMI: python hmi_voz.py):
%     банан / яблоко / апельсин -> entrega esa fruta en la mano
%     мусор -> toma lo que tiene en la mano (fruta o botella) y lo tira al bote
%     водка -> "robot borracho": lleva la botella a la mano tambaleándose y con una espiral al final
% - Movimiento en tiempo real. Requisitos: escenario creado y Simulink detenido.
% Para salir: Ctrl+C y después reset_ambiente_UR15
clc; close all

%% 1) Parámetros
metodo   = 1;          % 1 = quíntico | 2 = trapezoidal
graficar = true;       % gráficas de q, dq, ddq y trayectoria 3D en cada ciclo

% Orientaciones: columnas = ejes [n o a] de la herramienta vistos desde la base
R1 = [0 1  0;
      1 0  0;
      0 0 -1];         % a = (0,0,-1): pinza hacia abajo
c45 = sqrt(2)/2;
R2 = [-c45 0  c45;
        0  1   0;
      -c45 0 -c45];    % a = (0.71,0,-0.71): pinza inclinada 45° hacia la mano
                       % (la muñeca queda arriba: no toca los dedos de la persona ni el escritorio)

% Geometría [m] (base del robot al nivel de la mesa; posiciones de la BRIDA)
P_home = [0.6525, -0.1824, 0.7227];   % = HOME del Simulink [0 -90 -90 -90 90 180]°
xO  = [0.70, 0.85, 1.00, 0.68];        % posición de cada objeto en el escritorio
yO  = [-0.06, -0.06, -0.06, 0.12];     %   (plátano, manzana, naranja, botella)
cF  = [0.024, 0.038, 0.037, 0.255];    % altura del punto de agarre (la botella, del cuello)
wF  = [0.044, 0.080, 0.074, 0.090];    % ancho de cada objeto entre los dedos
Lg  = 0.130;                     % brida -> centro de agarre de la pinza
zA  = 0.40;                      % altura de aproximación
xM  = 0.75;  yM = 0.357; zP = 0.299;   % mano de la persona (superficie de la palma)
xB  = 0.10;  yB = 0.75;  zB = 0.0;     % sobre el bote de basura (brida al soltar)
xV  = xO(4);  yV = yO(4);  zAV = 0.75;  % botella de vodka y altura de aproximación
Rs  = 0.08;                            % radio inicial de la espiral del borracho
nombres = {'plátano', 'manzana', 'naranja', 'botella de vodka'};

%% 2) Reinicia la escena y lleva el robot a HOME
RoboDK_escena_UR15(-1, 1);
robot  = RoboDK_getRobot_UR15();
q_act  = deg2rad(robot.Joints());  q_act = q_act(:);
Q_home = ci_UR15(R1, P_home, q_act);
mover(robot, @(t) quintico(q_act, Q_home, 4, t), 4);

%% 3) Ciclo: espera un comando de voz y lo ejecuta
fprintf('\nEsperando comando (банан / яблоко / апельсин / мусор / водка)...\n');
while true
    cmd = leer_comando_voz();
    if cmd == 0, pause(0.1); continue; end

    if cmd == 5
        % ================= ВОДКА: botella a la mano, lento y tambaleándose =================
        fprintf('\n=== Водка: el robot borracho lleva la botella ===\n');
        fruta = 4;
        RoboDK_escena_UR15(1, fruta);
        zG = cF(4) + Lg;  zH = zP + cF(4) + Lg;
        P  = [P_home;  xV yV zAV;  xV yV zG;  xV yV zG;  xV yV zAV;
              xM yM-Rs zH+0.20;  xM yM zH+0.12;               % espiral que se cierra sobre la mano
              xM yM zH;  xM yM zH;  xM yM zH+0.12;  P_home];
        Tseg = [3.0 1.5 0.4 1.5 3.8 3.8 1.5 0.4 1.5 3.0];
        tambalea = [1 0 0 0 1 2 0 0 0 1];                     % 1 tambaleo | 2 espiral
        nom  = {'HOME','Sobre botella','Agarre','','Sube','Inicio espiral','Sobre la mano','Entrega','','Sube','HOME'};
        t_log = [];  q_log = [];  t0 = 0;  q_ini = Q_home;
        for k = 1:numel(Tseg)
            f = @(t) borracho(t, t0, P(k,:), P(k+1,:), Tseg(k), tambalea(k), R1, q_ini);
            [tk, qk] = mover(robot, f, Tseg(k));
            t_log = [t_log, t0 + tk];  q_log = [q_log, qk];  t0 = t0 + Tseg(k);   %#ok<AGROW>
            q_ini = qk(:, end);
            if k == 2, RoboDK_escena_UR15(2, fruta); end   % agarra la botella
            if k == 7, RoboDK_escena_UR15(3, fruta); end   % la deja en la mano
        end
        RoboDK_escena_UR15(0, fruta);
        robot.setJoints(rad2deg(Q_home.'));               % cierra exacto en HOME
    else
        if cmd == 4
            % ================= МУСОР: de la mano al bote =================
            fruta = RoboDK_escena_UR15(0, 1);              % fruta que tiene el humano
            if fruta == 0
                fprintf('\nМусор: el humano no tiene ninguna fruta en la mano.\n');
                continue
            end
            fprintf('\n=== Мусор: tirando %s al bote ===\n', nombres{fruta});
            RoboDK_escena_UR15(5, fruta);
            zH = zP + cF(fruta) + Lg;
            P  = [P_home;  xM yM zH+0.12;  xM yM zH;  xM yM zH+0.12;
                  xB yB zA;  xB yB zB;  xB yB zA;  P_home];
            Rw = {R1, R1, R1, R1, R1, R1, R1, R1};
            Tseg = [1.8 0.9 0.9 2.4 0.9 0.9 3.6];
            nom  = {'HOME','Sobre la mano','Toma de la mano','Sube','Sobre el bote','Suelta','Sube','HOME'};
            k_agarra = 2;  k_suelta = 5;  est_suelta = 4;
        else
            % ================= ENTREGA de la fruta en la mano =================
            fruta = cmd;
            fprintf('\n=== Entregando %s ===\n', nombres{fruta});
            RoboDK_escena_UR15(1, fruta);
            x  = xO(fruta);  y = yO(fruta);
            zE = zP + wF(fruta)/2 + 0.017;                 % centro de la fruta sobre la palma
            a2 = R2(:,3).';                                 % eje de aproximación con R2
            Pe = [xM yM zE] - Lg*a2;                        % brida al entregar
            Pa = Pe - 0.12*a2;                              % 12 cm antes, sobre el mismo eje
            P  = [P_home;  x y zA;  x y cF(fruta)+Lg;  x y zA;               % toma (R1)
                  Pa;  Pe;  Pa;                                           % entrega (R2)
                  P_home];
            Rw = {R1, R1, R1, R1, R2, R2, R2, R1};
            Tseg = [1.8 1.05 1.05 3.0 0.9 0.9 3.6];
            nom  = {'HOME','Aprox. fruta','Agarre','Sube','Frente a la mano','Entrega','Retira','HOME'};
            k_agarra = 2;  k_suelta = 5;  est_suelta = 3;
        end

        % --- Cinemática inversa de cada waypoint + verificación con CD ---
        Q = zeros(6, size(P,1));
        Q(:,1) = Q_home;
        for k = 2:size(P,1)-1
            Q(:,k) = ci_UR15(Rw{k}, P(k,:), Q(:,k-1));
        end
        Q(:,end) = Q_home;
        fprintf('%-17s %-20s %-3s %-45s %s\n', 'Punto', 'p [m]', 'R', 'q [deg]', 'error CD');
        for k = 1:size(P,1)
            Tk  = cd_UR15(Q(:,k));
            err = max([abs(Tk(1:3,4).' - P(k,:)), reshape(abs(Tk(1:3,1:3) - Rw{k}), 1, [])]);
            fprintf('%-17s [%5.2f %5.2f %5.2f]   R%d  [%s]  %.1e\n', nom{k}, P(k,:), ...
                    1 + isequal(Rw{k}, R2), sprintf('%7.1f', rad2deg(Q(:,k))), err);
        end

        % --- Ejecuta los tramos en tiempo real ---
        t_log = [];  q_log = [];  t0 = 0;
        for k = 1:numel(Tseg)
            f = @(t) tramo(t, Q(:,k), Q(:,k+1), P(k,:), P(k+1,:), Rw{k}, Rw{k+1}, Tseg(k), metodo);
            [tk, qk] = mover(robot, f, Tseg(k));
            t_log = [t_log, t0 + tk];  q_log = [q_log, qk];  t0 = t0 + Tseg(k);   %#ok<AGROW>
            if k == k_agarra, RoboDK_escena_UR15(2, fruta);          pause(0.2); end
            if k == k_suelta, RoboDK_escena_UR15(est_suelta, fruta); pause(0.3); end
        end
        RoboDK_escena_UR15(0, fruta);
    end
    fprintf('Listo. Esperando el siguiente comando...\n');

    % --- Gráficas ---
    if graficar
        p_log = zeros(3, size(q_log,2));
        for i = 1:size(q_log,2), Ti = cd_UR15(q_log(:,i)); p_log(:,i) = Ti(1:3,4); end
        [t_u, iu] = unique(t_log);  q_u = q_log(:, iu);
        tt  = t_u(1):0.01:t_u(end);
        qq  = interp1(t_u, q_u.', tt).';
        dq  = gradient(qq, 0.01);   ddq = gradient(dq, 0.01);
        titulo = {'Quíntico (articular)', 'Trapezoidal LSPB'};
        figure(1); clf
        subplot(3,1,1); plot(tt, rad2deg(qq)); ylabel('q [deg]'); grid on
        title(['Trayectoria articular - ' titulo{metodo}]);
        legend('q1','q2','q3','q4','q5','q6', 'Location', 'eastoutside');
        subplot(3,1,2); plot(tt, dq);  ylabel('dq [rad/s]');    grid on
        subplot(3,1,3); plot(tt, ddq); ylabel('ddq [rad/s^2]'); xlabel('t [s]'); grid on
        figure(2); clf
        plot3(p_log(1,:), p_log(2,:), p_log(3,:), 'b', 'LineWidth', 1.5); hold on
        plot3(P(:,1), P(:,2), P(:,3), 'ro', 'MarkerFaceColor', 'r');
        text(P(:,1), P(:,2), P(:,3), nom, 'FontSize', 8);
        axis equal; grid on; xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
        title('Trayectoria cartesiana de la brida'); view(135, 25);
        drawnow
    end
end

%% ---------- Funciones locales ----------
function q = tramo(t, Qa, Qb, Pa, Pb, Ra, Rb, T, metodo)
% Configuración articular del tramo en el instante t
persistent q_prev
if t == 0 || isempty(q_prev), q_prev = Qa; end
if metodo == 1
    q = quintico(Qa, Qb, T, t);                          % quíntico articular
else
    s = trapezoidal(T, t);
    if isequal(Ra, Rb)
        q = ci_UR15(Ra, Pa + (Pb - Pa)*s, q_prev);       % línea recta cartesiana + CI
    else
        q = Qa + (Qb - Qa)*s;                            % cambio de orientación: articular
    end
end
q_prev = q;
end

function q = borracho(t, t0, Pa, Pb, T, tambalea, R, Q0)
% Tramo cartesiano con escala quíntica + tambaleo irregular (suma de senos) y CI en cada paso.
% El tambaleo vale cero al inicio y al final del tramo, así agarra y entrega con precisión.
persistent q_prev
if t == 0 || isempty(q_prev), q_prev = Q0; end
s = t/T;  s5 = 10*s^3 - 15*s^4 + 6*s^5;               % polinomio quíntico normalizado
p = Pa + (Pb - Pa)*s5;
if tambalea == 2                                      % espiral que se cierra sobre Pb
    r  = norm(Pa(1:2) - Pb(1:2))*(1 - s5);
    ph = atan2(Pa(2) - Pb(2), Pa(1) - Pb(1)) + 2*pi*1.5*s5;
    p(1:2) = Pb(1:2) + r*[cos(ph), sin(ph)];
elseif tambalea == 1
    tg = t0 + t;  e = sin(pi*s)^2;
    d = [sin(1.3*tg) + 0.5*sin(3.1*tg + 1), ...
         sin(0.9*tg + 0.5) + 0.6*sin(2.3*tg), ...
         0.5*sin(1.7*tg + 2) + 0.3*sin(3.7*tg)];
    p = p + 0.07*e*d;
end
q = ci_UR15(R, p, q_prev);
q_prev = q;
end

function [tk, qk] = mover(robot, f, T)
% Reproduce f(t) en tiempo real: cada envío usa el tiempo transcurrido de verdad
tk = [];  qk = [];
reloj = tic;  q = f(0);
robot.setJoints(rad2deg(q(:).'));
while true
    t = min(toc(reloj), T);
    q = f(t);
    robot.setJoints(rad2deg(q(:).'));
    tk(end+1) = t;  qk(:, end+1) = q(:);   %#ok<AGROW>
    if t >= T, break; end
    pause(0.01);
end
end
