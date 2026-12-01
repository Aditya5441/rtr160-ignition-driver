function build_sensor_layer(mdl)
%BUILD_SENSOR_LAYER  Add sensor subsystems (plain Simulink library blocks, no code) to your ignition model.
%
%  build_sensor_layer            % uses the current model (bdroot)
%  build_sensor_layer('ign_circuit')
%
%  Creates Sensor_MAP, Sensor_TPS, Sensor_ECT, Sensor_IAT and Sensor_Knock below your diagram, each with one input
%  and one output. You then wire each one between its From Workspace signal and the Mux (see the notes at the end).
%  Every sensor except Sensor_Knock has a bypass: fault_mode = 0 gives the ideal signal, 1 gives the faulty sensor.
%  All parameters are workspace variables (defaults below), so you tune them without touching the blocks.
%  Crank (trigger) jitter/glitches are NOT built here: use the existing ign_ctrl hooks cal.edgeJitter / cal.glitchFrac
%  through the 'ign_test' appdata, or crank_gen_block.m.
if nargin < 1 || isempty(mdl), mdl = bdroot; end
load_system(mdl);

% ---- parameters (base workspace); change here or at the command line ----
def = struct( ...
    'Ts_ctrl',    10e-6, ...   % s, must match the Unit Delay and cal.Ts
    'fault_mode', 0, ...       % 0 = ideal sensors, 1 = faulty sensors
    'map_gain',   1.01, 'map_off', 0.5, 'map_noise', 0.3, 'map_tau', 0.010, ...   % kPa
    'tps_off',    0.5,  'tps_noise', 0.2, ...                                     % %
    'ect_off',    1.0,  'ect_tau', 5, ...                                         % degC, s
    'iat_off',    1.0,  'iat_tau', 10, ...                                        % degC, s
    'knock_thr',  1.0,  'knock_noise', 0);                                        % integral level, noise std (0 = ideal)
f = fieldnames(def);
for i = 1:numel(f)
    if evalin('base', ['exist(''' f{i} ''',''var'')']) == 0, assignin('base', f{i}, def.(f{i})); end
end

% ---- subsystems ----
y = 800;  step = 140;  x = 100;
mk(mdl, 'Sensor_MAP',   {{'gain','map_gain'}, {'bias','map_off'}, {'noise','map_noise'}, {'lag','map_tau'}, {'sat','0','120'}}, [x y x+120 y+60], true);
mk(mdl, 'Sensor_TPS',   {{'bias','tps_off'}, {'noise','tps_noise'}, {'sat','0','100'}}, [x y+step x+120 y+step+60], true);
mk(mdl, 'Sensor_ECT',   {{'bias','ect_off'}, {'lag','ect_tau'}}, [x y+2*step x+120 y+2*step+60], true);
mk(mdl, 'Sensor_IAT',   {{'bias','iat_off'}, {'lag','iat_tau'}}, [x y+3*step x+120 y+3*step+60], true);
mk(mdl, 'Sensor_Knock', {{'noise','knock_noise'}, {'thresh','knock_thr'}, {'toDouble'}}, [x y+4*step x+120 y+4*step+60], false);

fprintf(['Sensor subsystems added below the diagram of %s.\n' ...
    'Wire each one: From Workspace signal -> Sensor_xxx -> Mux input.\n' ...
    '  MAP: map_kPa   TPS: sig_throttle (check name)   ECT/IAT: your ECT/IAT source   Knock: cyc_knock_integral\n' ...
    'Knock: when Sensor_Knock feeds the Mux knock slot, ign_wrap uses it directly (no workspace fallback).\n' ...
    'Set the solver max step <= Ts_ctrl.\n'], mdl);
end

function mk(mdl, name, stages, pos, bypass)
sys = [mdl '/' name];
add_block('built-in/Subsystem', sys, 'Position', pos);
Simulink.SubSystem.deleteContents(sys);
add_block('built-in/Inport', [sys '/in'], 'Position', [20 100 50 114]);
prev = 'in';  x = 100;
for k = 1:numel(stages)
    s = stages{k};  nm = sprintf('b%d', k);  p = [x 90 x+50 124];
    switch s{1}
        case 'gain'
            add_block('simulink/Math Operations/Gain', [sys '/' nm], 'Position', p, 'Gain', s{2});
        case 'bias'
            add_block('simulink/Math Operations/Bias', [sys '/' nm], 'Position', p, 'Bias', s{2});
        case 'lag'
            add_block('simulink/Continuous/Transfer Fcn', [sys '/' nm], 'Position', p, ...
                'Numerator', '[1]', 'Denominator', ['[' s{2} ' 1]']);
        case 'sat'
            add_block('simulink/Discontinuities/Saturation', [sys '/' nm], 'Position', p, ...
                'LowerLimit', s{2}, 'UpperLimit', s{3});
        case 'noise'   % Sum + Band-Limited White Noise, std = value; Cov = std^2 * Ts
            add_block('simulink/Math Operations/Sum', [sys '/' nm], 'Position', p, 'Inputs', '++');
            nn = [nm 'n'];
            add_block('simulink/Sources/Band-Limited White Noise', [sys '/' nn], ...
                'Position', [x 170 x+50 204], 'Cov', [s{2} '^2*Ts_ctrl'], 'Ts', 'Ts_ctrl');
            add_line(sys, [prev '/1'], [nm '/1'], 'autorouting', 'on');
            add_line(sys, [nn '/1'], [nm '/2'], 'autorouting', 'on');
            prev = nm;  x = x + 90;  continue
        case 'thresh'
            add_block('simulink/Logic and Bit Operations/Compare To Constant', [sys '/' nm], 'Position', p, ...
                'relop', '>=', 'const', s{2});
        case 'toDouble'
            add_block('simulink/Signal Attributes/Data Type Conversion', [sys '/' nm], 'Position', p, ...
                'OutDataTypeStr', 'double');
    end
    add_line(sys, [prev '/1'], [nm '/1'], 'autorouting', 'on');
    prev = nm;  x = x + 90;
end
if bypass
    add_block('simulink/Signal Routing/Switch', [sys '/byp'], 'Position', [x 90 x+40 150], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
    add_block('simulink/Sources/Constant', [sys '/fm'], 'Position', [x-60 230 x-20 250], 'Value', 'fault_mode');
    add_line(sys, [prev '/1'], 'byp/1', 'autorouting', 'on');
    add_line(sys, 'fm/1',      'byp/2', 'autorouting', 'on');
    add_line(sys, 'in/1',      'byp/3', 'autorouting', 'on');
    prev = 'byp';  x = x + 80;
end
add_block('built-in/Outport', [sys '/out'], 'Position', [x 100 x+30 114]);
add_line(sys, [prev '/1'], 'out/1', 'autorouting', 'on');
end