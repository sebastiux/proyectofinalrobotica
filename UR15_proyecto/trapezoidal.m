function [s, ds, dds] = trapezoidal(T, t, frac)
% Perfil trapezoidal de velocidad (LSPB: tramo lineal con mezclas parabólicas)
% Escala normalizada s(t) de 0 a 1 en el tiempo T:
%   aceleración constante -> velocidad constante -> desaceleración constante
%   T    : duración [s]
%   t    : instante (0 <= t <= T)
%   frac : fracción de T que dura cada rampa (0 < frac <= 0.5, por defecto 0.25)
% Uso: p(t) = p0 + (pf - p0)*s(t)

if nargin < 3, frac = 0.25; end
tb   = frac*T;                 % duración de la rampa
vmax = 1/(T - tb);             % velocidad del tramo constante (normalizada)
acc  = vmax/tb;                % aceleración de las rampas
t = min(max(t, 0), T);

if t < tb                                  % acelera
    s = 0.5*acc*t^2;           ds = acc*t;            dds = acc;
elseif t < T - tb                          % velocidad constante
    s = 0.5*acc*tb^2 + vmax*(t - tb);   ds = vmax;    dds = 0;
else                                       % desacelera
    s = 1 - 0.5*acc*(T - t)^2; ds = acc*(T - t);      dds = -acc;
end
