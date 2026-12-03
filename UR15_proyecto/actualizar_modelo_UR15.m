%% actualizar_modelo_UR15.m - Aplica al Simulink la versión final (córrelo una vez)
%  - Bloque de trayectorias: entrega de frutas por voz (quíntico / trapezoidal), discreto a 8 ms
%  - Bloque de control: posición + orientación (herramienta hacia abajo)
%  - Integrator: condición inicial con la herramienta hacia abajo
%  - Stop Time = inf y simulación al ritmo del tiempo real (pacing)
mdl  = 'Cntr_Cin_UR15_RoboDk';
here = fileparts(mfilename('fullpath'));
open_system(fullfile(here, [mdl '.slx']));

leer = @(f) leer_utf8(fullfile(here, f));

charts = find(sfroot, '-isa', 'Stateflow.EMChart');
ok = [false false];
for i = 1:numel(charts)
    ch = charts(i);
    if ~startsWith(ch.Path, mdl), continue; end
    if contains(ch.Name, 'Planificaci')
        ch.Script      = leer('codigo_bloque_trayectorias.txt');
        ch.ChartUpdate = 'DISCRETE';
        ch.SampleTime  = '8e-3';
        ok(1) = true;
    elseif contains(ch.Name, 'Control Cinematico')
        ch.Script = leer('codigo_bloque_control.txt');
        ok(2) = true;
    elseif contains(ch.Name, 'Mover')
        ch.Script = leer('codigo_bloque_mover.txt');
    elseif contains(ch.Name, 'inversa')
        ch.Script = leer('codigo_bloque_ci.txt');
    end
end
if ~all(ok)
    error('No encontré el bloque de trayectorias o el de control en %s', mdl);
end

integ = find_system(mdl, 'BlockType', 'Integrator');
set_param(integ{1}, 'InitialCondition', '[0; -pi/2; -pi/2; -pi/2; pi/2; pi]');
set_param(mdl, 'StopTime', 'inf', 'SolverName', 'ode1');   % Euler: 1 evaluación por paso (más rápido)
try
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', 1);    % 1 s simulado = 1 s real
catch
    warning('Activa a mano: Run > Simulation Pacing > tiempo real (1x)');
end
save_system(mdl);
disp('Modelo actualizado y guardado.');

function txt = leer_utf8(f)
try
    txt = fileread(f, 'Encoding', 'UTF-8');
catch
    fid = fopen(f, 'r', 'n', 'UTF-8');  txt = fread(fid, '*char').';  fclose(fid);
end
end
