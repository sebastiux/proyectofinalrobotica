function q = ci_UR15(R, p, q_prev)
% Cinemática inversa geométrica del UR15 (tu método, en forma de función)
%   R      : matriz de rotación deseada 3x3 = [n o a]
%   p      : posición deseada de la brida [x y z] en metros (respecto a la base)
%   q_prev : (opcional) solución anterior [rad]; elige el ángulo equivalente
%            más cercano para que la trayectoria no dé vueltas de 360°
%   q      : ángulos articulares [rad], vector columna 6x1

%% Parámetros de DH del UR15
d1=0.2186; d4=0.1824; d5=0.1361; d6=0.1434;
a2=-0.6475; a3=-0.5164;

%% Pose deseada
nx=R(1,1); ox=R(1,2); ax=R(1,3); px=p(1);
ny=R(2,1); oy=R(2,2); ay=R(2,3); py=p(2);
nz=R(3,1); oz=R(3,2); az=R(3,3); pz=p(3);

%% Solución de CI
r2 = (px-ax*d6)^2 + (py-ay*d6)^2 - d4^2;
if r2 < 0, error('ci_UR15: posición fuera del alcance (q1)'); end
q1=atan2(py-ay*d6,px-ax*d6)-atan2(-d4, +sqrt(r2));

S5=+sqrt((-sin(q1)*nx + cos(q1)*ny)^2 + (-sin(q1)*ox + cos(q1)*oy)^2);
if S5 < 1e-6, error('ci_UR15: singularidad de muñeca (q5 = 0)'); end
q5=atan2(S5,sin(q1)*ax-cos(q1)*ay);
q6=atan2(((-sin(q1)*ox + cos(q1)*oy)/(S5)),((sin(q1)*nx - cos(q1)*ny)/(S5)));

q234=atan2((-az/S5),(-(cos(q1)*ax + sin(q1)*ay)/(S5)));
B1= (cos(q1)*px + sin(q1)*py - d5*sin(q234) + d6*cos(q234)*S5);
B2= (pz - d1 + d5*cos(q234)+d6*sin(q234)*S5);
A= -2*B2*a2;
B=  2*B1*a2;
C= +B1^2 + B2^2 + a2^2 - a3^2;
if A^2 + B^2 - C^2 < 0, error('ci_UR15: posición fuera del alcance (q2)'); end
q2=atan2(B,A) - atan2(C, +sqrt(A^2 + B^2 - C^2));
q23=atan2((B2-a2*sin(q2))/(a3),(B1-a2*cos(q2))/a3);
q3=q23-q2;
q4=q234-q23;

%% Normaliza a [-pi, pi] (sustituye los +-2*pi manuales)
q = atan2(sin([q1;q2;q3;q4;q5;q6]), cos([q1;q2;q3;q4;q5;q6]));

%% Continuidad con la solución anterior
if nargin > 2 && ~isempty(q_prev)
    q_prev = q_prev(:);
    dq = q - q_prev;
    q  = q_prev + atan2(sin(dq), cos(dq));
end
