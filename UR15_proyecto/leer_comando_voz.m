function cmd = leer_comando_voz(descartar)
% Lee sin bloquear el comando que deja la HMI (hmi_voz.py / voz_robot.py) en comando_voz.txt
% cmd = 1 plátano | 2 manzana | 3 naranja | 4 basura | 5 vodka | 0 sin comando
% leer_comando_voz(true) descarta el comando pendiente
% Cada ~1 s escribe estado_matlab.txt para que la HMI sepa que MATLAB está escuchando

persistent archivo latido t_latido t_rev
if isempty(archivo)
    carpeta  = fileparts(mfilename('fullpath'));
    archivo  = fullfile(carpeta, 'comando_voz.txt');
    latido   = fullfile(carpeta, 'estado_matlab.txt');
    t_latido = tic;  t_rev = tic;
    escribir_latido(latido);
end
if toc(t_latido) > 1
    escribir_latido(latido);
    t_latido = tic;
end

cmd = 0;
quiere_descartar = nargin > 0 && descartar;
if ~quiere_descartar && toc(t_rev) < 0.1, return; end   % revisa el archivo 10 veces/s (no cada 8 ms)
t_rev = tic;
if ~isfile(archivo), return; end
if quiere_descartar
    delete(archivo);
    return
end
try
    cmd = str2double(strtrim(fileread(archivo)));
    delete(archivo);
catch
    cmd = 0;          % la HMI lo estaba escribiendo: se lee en el siguiente paso
end
if isnan(cmd) || cmd < 1 || cmd > 5, cmd = 0; end
end

function escribir_latido(f)
fid = fopen(f, 'w');
if fid > 0
    fprintf(fid, 'MATLAB escuchando');
    fclose(fid);
end
end
