function [q, dq, ddq, c] = quintico(q0, qf, T, t, v0, vf, a0, af)
% Polinomio quíntico  q(t) = c0 + c1 t + c2 t^2 + c3 t^3 + c4 t^4 + c5 t^5
% Condiciones de frontera: posición, velocidad y aceleración en t=0 y t=T
%   q0, qf : posición inicial / final (escalar o vector columna, una fila por articulación)
%   T      : duración del tramo [s]
%   t      : instante a evaluar (0 <= t <= T)
%   v0, vf, a0, af : (opcionales) velocidades y aceleraciones de frontera (0 por defecto)
%   c      : coeficientes [c0 ... c5] (una fila por articulación)

q0 = q0(:);  qf = qf(:);  n = numel(q0);
if nargin < 5, v0 = zeros(n,1); end
if nargin < 6, vf = zeros(n,1); end
if nargin < 7, a0 = zeros(n,1); end
if nargin < 8, af = zeros(n,1); end
v0 = v0(:) + zeros(n,1);  vf = vf(:) + zeros(n,1);     % acepta escalar o vector
a0 = a0(:) + zeros(n,1);  af = af(:) + zeros(n,1);

% Sistema de 6 ecuaciones:  M * c = b
M = [1  0   0     0       0        0;        % q(0)   = q0
     0  1   0     0       0        0;        % dq(0)  = v0
     0  0   2     0       0        0;        % ddq(0) = a0
     1  T   T^2   T^3     T^4      T^5;      % q(T)   = qf
     0  1   2*T   3*T^2   4*T^3    5*T^4;    % dq(T)  = vf
     0  0   2     6*T     12*T^2   20*T^3];  % ddq(T) = af
b = [q0.'; v0(:).'; a0(:).'; qf.'; vf(:).'; af(:).'];
c = (M \ b).';                               % n x 6

t = min(max(t, 0), T);
q   = c * [1; t; t^2; t^3; t^4; t^5];
dq  = c * [0; 1; 2*t; 3*t^2; 4*t^3; 5*t^4];
ddq = c * [0; 0; 2; 6*t; 12*t^2; 20*t^3];
