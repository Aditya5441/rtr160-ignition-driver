%% USAGE:  run_all_tests            all 89 tests (edit cfg.runTests to stage)
%%         run_all_tests(72:89)     selected test IDs, returns the results table
%%         run_all_tests('qual')    qualification run: phases P0-P6, FMEA coverage, release decision (dvpr_report.csv, fmea_coverage.csv)
%%         run_all_tests('qual', struct('id',75,'reason','...','owner','Aditya'))   same, with a formal waiver
%% run_all_tests.m   (v9: 89 tests; 72-89 = gap tests: ign_wrap, sensor/cam/knock/Vbat faults, held-out ML monitor, no Simulink. 1-35 = v6 tests, run with the controller forced to its v1 4-input behaviour so they stay
%%                    comparable; 36-50 = full-system Simulink tests; 51-62 = controller unit tests (no Simulink, mini RL coil model);
%%                    63 = load-dump level; 64-71 = ML sensor monitor, learned knock map, tip-in, ECT x load trim, persistence (no Simulink))
% Regression suite for the current-controlled ignition coil driver.
%   Tests  1-16 : electrical performance, corners, Monte Carlo, faults, sweeps
%   Tests 17-26 : voltage margin vs engine map, gap wear, fouled plug, open/short plug,
%                 switch stress, battery extremes, harness resistance, efficiency, high-rpm window
%   Tests 27-33 : crank-signal (60-2 wheel) decoding and timing, standalone (no Simulink needed)
%   Tests 64-71 : controller extensions (need the engine's pl_* export for 64-67; run Engine_model.m first)
% Prints a PASS/FAIL table and saves test_result_v8.csv + test_all_runs.csv.
%
% v4 changes: coil raised to Lm 3.8 mH (total 3.98 mH, Isat 7 A); Test 14 renamed (plausibility
% cut-off in ign_ctrl.m); test_all_runs.csv now has L_H, Rarc_ohm, gain columns for Test 12 diagnosis.
% The Simulink coil block must be set to L = 3.8e-3, L_sat = 3.93e-4, magnetic_flux_sat = 2.66e-2.
%
% BEFORE YOU RUN: edit section 1 (names of your model, signals, variables).
function summary = run_all_tests(ids, waivers)
% (a function, so it never clears or overwrites variables in your base workspace)
if nargin > 0 && (ischar(ids) || isstring(ids))      % run_all_tests('qual') or run_all_tests('qual', waivers): industry-style qualification run (see qualRun below)
    if strcmpi(ids, 'tune'), summary = gTuneMl();  return, end      % test('tune'): re-tune the ML monitor on training profiles
    if nargin < 2, waivers = []; end
    summary = qualRun(waivers);  return
end
clc;

%% ===================== 1. CONFIG (EDIT THIS) =====================
cfg.model    = 'ign_circuit';      % your .slx name, no extension
cfg.stop     = 25e-3;              % default stop time (s)
cfg.runTests = 1:89;               % which tests to run. Stage it: 27:33, then 2, then [1 2 3], ...  (64:89 = no Simulink run)
if nargin > 0 && ~isempty(ids), cfg.runTests = ids; end   % qualRun (below) passes the test IDs it needs

% Logged signals (created by add_logging.m, To Workspace blocks, format = Timeseries)
cfg.sig.Icoil = 'Icoil';           % primary coil current (A)
cfg.sig.Vsec  = 'Vsec';            % secondary voltage (V)
cfg.sig.Isec  = '';                % '' = derive arc current as Vsec / gap resistance (no sensor in model)
cfg.sig.Rgap  = 'Rgap_cmd';        % gap resistance command (ohm)
cfg.sig.Vsw   = 'Vsw';             % switch voltage (V) from the voltage sensor across Q1

% Workspace variables the model reads. '' = not a variable (set through cfg.blk / cfg.coil / controller hooks).
cfg.var.Vbat    = 'Vbat';
cfg.var.rpm     = 'ecu_rpm';          % the model's rpm From Workspace block reads ecu_rpm
cfg.var.Vbd     = 'Vbd';
cfg.var.L       = '';
cfg.var.Isat    = '';
cfg.var.Rpri    = '';
cfg.var.Rbat    = '';
cfg.var.Rarc    = '';
cfg.var.Rshunt  = '';
cfg.var.Ithresh = '';
cfg.var.gain    = '';
cfg.var.offset  = '';
cfg.var.noise   = '';
cfg.var.stuck   = '';

% FULL-SYSTEM signals: names of the workspace variables read by the From Workspace blocks of the new circuit.
% Every simulation gets constant timeseries for these (legacy tests 1-35: neutral values, controller forced to v1 mode;
% tests 36-45: the values of that test, with a generated 60-2 trigger). '' = the model does not read that signal.
% These are the names used in YOUR circuit (Constant blocks). Format 'scalar' = Constant block (value is set directly);
% 'ts' = From Workspace block (a constant timeseries is set; for the trigger a generated 60-2 pulse train).
% NOTE: with a scalar Trigger the 60-2 signal cannot be generated, so the tests run without crank-angle scheduling
% (Trigger = NaN) and the angle-based checks are skipped. Use a From Workspace block for Trigger and set trig = 'ts'.
% Names = what YOUR From Workspace / Constant blocks read. Preflight must show no [!] for these (a name the model does not read
% means the tests silently run with the engine's own signals instead of the test values).
cfg.sys    = struct('rpm','ecu_rpm', 'map','map_kPa', 'trig','trigger_60_2', 'tps','TPS_ts', 'ect','ECT', 'iat','IAT', 'enable','Enable');
cfg.sysFmt = struct('rpm','ts', 'map','ts', 'trig','ts', 'tps','ts', 'ect','scalar', 'iat','scalar', 'enable','scalar');
cfg.sysDef = struct('MAP',100, 'TPS',50, 'ECT',80, 'IAT',30, 'enable',1);   % neutral values: no trim, no idle, enabled

% Values typed into blocks. Format: {block path, parameter, scale}; value written = value_in_SI * scale.
cfg.blk.Rpri   = {'ign_circuit/Nonlinear Transformer', 'Req', 1};  % 0.6 ohm coil primary resistance (Ohm)
cfg.blk.Rbat   = {'ign_circuit/Resistor2', 'R', 1};                % 0.02 ohm battery/harness resistance (Ohm)
cfg.blk.Rarc   = {'ign_circuit/Relay', 'OnOutputValue', 1};        % 12e3 ohm gap resistance while arcing
cfg.blk.Rshunt = {'ign_circuit/Relay', 'OffOutputValue', 1};       % 1e9 ohm gap resistance while not arcing

% Coil T1 (Nonlinear Transformer): total primary L = magnetizing L + leakage (3.8 mH + 0.18 mH = 3.98 mH).
% Saturation flux is scaled with Lm*Isat, so the nominal coil reproduces the model exactly.
% The coil saturates at 7 A, so flux_sat = Lm * 7 A = 2.66e-2 Wb.
% With always = true every run uses this coil, so results do not depend on the saved model's coil values.
cfg.coil = struct('path','ign_circuit/Nonlinear Transformer', ...
    'Lleak',1.8e-4, 'Lm0',3.8e-3, 'Lsat0',3.93e-4, 'phi0',3.8e-3*7, 'Isat0',7, 'always',true);

% ---- REFERENCE COIL for the size / weight comparison (Test 35) ----
% REPLACE these with the existing TVS coil of a similar engine. The defaults below are only the
% fixed-dwell figures from your slide (3 mH, 12 A), NOT TVS data. Leave mass_g / vol_cm3 = NaN if unknown.
cfg.ref = struct('name','slide fixed-dwell coil (placeholder, replace with TVS data)', ...
    'L',3.0e-3, 'Ipk',12, 'mass_g',NaN, 'vol_cm3',NaN);

% Controller calibration used by ign_ctrl.m (hooks only work with the provided ign_ctrl.m)
cfg.ctrl = struct('Ilimit0', 9.0, 'Ltot', [], 'Rtot', []);   % Ltot/Rtot filled from the circuit by readFromModel

% Nominal values (match your model)
nom = struct('Vbat',12,'rpm',3000,'L',3.98e-3,'Isat',7,'Rpri',0.6,'Rbat',0.02,'Rarc',12e3, ...
             'Ithresh',6.2,'Vbd',20.5e3,'Rshunt',1e9, ...
             'gain',1,'offset',0,'noise',0,'stuck',0);
% nominal breakdown voltage = the Vbd your engine model left in the base workspace
try, nom.Vbd = double(evalin('base','Vbd(1)')); catch, end

% The model reads Vbat, rpm and Vbd from the base workspace. If they were cleared, the model
% cannot compile, so recreate any missing one from the nominal values.
for nm = {'Vbat','rpm','Vbd'}
    if ~evalin('base', sprintf('exist(''%s'',''var'')', cfg.var.(nm{1})))
        assignin('base', cfg.var.(nm{1}), nom.(nm{1}));
        fprintf('  [!] base workspace had no "%s": created it = %g (nominal)\n', cfg.var.(nm{1}), nom.(nm{1}));
        if strcmp(nm{1},'Vbd')
            fprintf('      Run your Engine_model script first if you want the real breakdown voltage.\n');
        end
    end
end

% Spec and limits
spec.Emin       = 20e-3;   % J    spark energy
spec.Tmin       = 1e-3;    % s    spark duration
spec.Imax       = 7;       % A    coil current limit
spec.dwellMax   = 6.2e-3;  % s    max allowed charge time (ign_ctrl cal.tDwellMax = 6 ms + margin)
spec.arcIthr    = 5e-3;    % A    secondary current above this = arc present
spec.arcMode    = 'longest'; % 'longest' | 'first' | 'sum' | 'span' (see debug_arc.m)
spec.chargeIthr = 0.05;    % A    primary current above this = charging
spec.Ecoil_fixed= 216e-3;  % J    fixed-dwell coil rating from your slide (12 A)
spec.marginMin  = 1.2;     % -    required available/required voltage ratio
spec.gapMaxOK   = 1.0;     % mm   gap the coil must still fire at (worn plug)
spec.RshMinOK   = 1e6;     % ohm  fouling level that must still spark
spec.VswMax     = 510;     % V    derated switch voltage limit = 85% of a 600 V part
spec.PswMax     = 5;       % W    average switch dissipation limit (placeholder, state a basis)
spec.Ron        = 0.01;    % ohm  switch on-resistance
spec.tOff       = 200e-9;  % s    switch turn-off time (placeholder, for loss estimate)
spec.sparksPerRev = 0.5;   % -    1 spark per 2 revs (single cylinder, 4-stroke)
spec.nTurns     = 100;     % -    coil turns ratio
spec.dwellFrac  = 1.0;     % -    charge time must fit in one rev (single cylinder: one spark per 720 deg, so coil has ~2 revs)
spec.rpmErrMax  = 0.03;    % -    crank decoder rpm error limit (3 %)
spec.angErrMax  = 1.0;     % deg  spark angle error limit

% Read nominal values from the circuit model (and the few controller values from ign_ctrl.m).
cfg.readModel = true;
if cfg.readModel
    [nom, cfg, spec] = readFromModel(nom, cfg, spec);
end

% ---- BASELINE (Test 34) and REFERENCE COIL (Test 35), derived from the engine we built ----
% A conventional system cannot regulate current, so its fixed dwell must deliver the full-load current at the LOWEST normal
% battery voltage (9 V). The engine's worst case (full load, 1000 rpm, 19.9 kV required) is what the controller's full-charge
% current nom.Ithresh covers with kMargin 1.5, so that is the current the baseline must reach at 9 V. At higher battery voltage
% the same dwell then overshoots, and the baseline coil must be rated for the peak at 16 V.
base.Vlow = 9;
base.R    = nom.Rpri + nom.Rbat + spec.Ron + 0.01;           % primary loop: coil + harness + switch + sense resistor
base.L    = nom.L;                                           % same inductance as the design (isolates the effect of current control)
base.Ireq = nom.Ithresh;                                     % A, full-load charge current (cal.Itgt)
base.td   = -(base.L/base.R)*log(1 - base.Ireq*base.R/base.Vlow);                 % s, fixed dwell
base.Ipk  = @(V) (V/base.R)*(1 - exp(-base.td*base.R/base.L));                      % peak current vs battery voltage (unsaturated)
base.Isat = ceil(base.Ipk(16));                              % A, coil must not saturate at the 16 V peak
cfg.ref   = struct('name','engine-derived fixed-dwell coil (same L, no current control)', ...
    'L',base.L, 'Ipk',base.Ipk(16), 'mass_g',NaN, 'vol_cm3',NaN);
spec.Ecoil_fixed = 0.5*base.L*base.Ipk(16)^2;                % J, used by Test 15
fprintf('Baseline: fixed dwell %.2f ms, peak %.1f A at 9 V / %.1f A at 14.5 V / %.1f A at 16 V, coil Isat %d A, stored energy %.0f mJ\n', ...
    base.td*1e3, base.Ipk(9), base.Ipk(14.5), base.Ipk(16), base.Isat, spec.Ecoil_fixed*1e3);

% Required breakdown voltage [V] from the RTR 160 engine model: rows = load (MAP/100 kPa), columns = rpm.
% Same table as cal.VbdMap in ign_ctrl.m (kV there).
eng.rpm  = 1000:1000:10000;
eng.load = (20:10:100)/100;
eng.Vbd  = 1e3*[
                 5.2 3.1 2.9 2.9 2.4 2.6 3 3.1 3 3.1;
                 5.2 4.5 4.1 4.1 3.5 3.7 4.1 4.3 4.2 4.3;
                 6.6 5.9 5.4 5.4 4.6 4.9 5.4 5.5 5.4 5.5;
                 8.4 7.4 6.8 6.8 5.9 6.2 6.8 7 6.7 6.8;
                 10.3 9 8.3 8.2 7.2 7.6 8.4 8.5 8.1 8.1;
                 12.4 10.8 9.9 9.8 8.8 9 10 10.2 9.7 9.7;
                 14.7 12.6 11.9 11.6 10.5 10.6 11.7 12 11.4 11;
                 18.3 15 14 13.6 12.8 12.6 13.5 13.6 13.1 11.8;
                 19.9 16.3 15.3 14.8 14.3 13.8 14 14 13.1 11.8;
               ];

%% ===================== 2. TEST DEFINITIONS =====================
tests = {};

% ---- 1-8: nominal, corners, rpm ----
tests{end+1} = mk(1 ,'Nominal 9 V, 3000 rpm'   ,'spec',{struct('Vbat',9)});
tests{end+1} = mk(2 ,'Nominal 12 V, 3000 rpm'  ,'spec',{struct('Vbat',12)});
tests{end+1} = mk(3 ,'Nominal 14.5 V, 3000 rpm','spec',{struct('Vbat',14.5)});
tests{end+1} = mk(4 ,'High voltage 16 V'       ,'spec',{struct('Vbat',16)});
tests{end+1} = mk(5 ,'Cranking 6 V (safe only)','safe',{struct('Vbat',6)});
tests{end+1} = mk(6 ,'Idle 1000 rpm, 12 V'     ,'spec',{struct('Vbat',12,'rpm',1000,'stop',70e-3)});
tests{end+1} = mk(7 ,'6000 rpm, 12 V'          ,'spec',{struct('Vbat',12,'rpm',6000)});
tests{end+1} = mk(8 ,'6000 rpm, 9 V (worst)'   ,'spec',{struct('Vbat',9 ,'rpm',6000)});

% ---- 9-10: temperature (copper tempco 0.00393/degC on primary resistance) ----
rT = @(T) 1 + 0.00393*(T-20);
tests{end+1} = mk(9 ,'Cold -20 C (9 V, 14.5 V)','spec',{ ...
    struct('Vbat',9   ,'Rpri',nom.Rpri*rT(-20)), struct('Vbat',14.5,'Rpri',nom.Rpri*rT(-20))});
tests{end+1} = mk(10,'Hot 120 C (9 V, 14.5 V)' ,'spec',{ ...
    struct('Vbat',9   ,'Rpri',nom.Rpri*rT(120)), struct('Vbat',14.5,'Rpri',nom.Rpri*rT(120))});

% ---- 11: sensor imperfections ----
tests{end+1} = mk(11,'Sense noise/offset/gain','spec',{ ...
    struct('Vbat',9   ,'noise',0.05,'offset',0.10,'gain',0.97), ...
    struct('Vbat',14.5,'noise',0.05,'offset',-0.10,'gain',1.03)});

% ---- 12: Monte Carlo ----
rng(1); N = 50; mc = cell(1,N);
for k = 1:N
    mc{k} = struct('Vbat',9+5.5*rand, ...
        'L',   nom.L   *(1+0.10*(2*rand-1)), ...
        'Rpri',nom.Rpri*(1+0.20*(2*rand-1)), ...
        'Rarc',nom.Rarc*(1+0.20*(2*rand-1)), ...
        'gain',1+0.05*(2*rand-1));
end
tests{end+1} = mk(12,'Monte Carlo (50 runs, +-10..20%)','spec',mc);

% ---- 13-14: fault injection ----
tests{end+1} = mk(13,'Fault: under-voltage 5 V','safe',{struct('Vbat',5)});
tests{end+1} = mk(14,'Fault: sense stuck at 0 A (plausibility cut-off)','safe',{struct('Vbat',12,'stuck',1)});

% ---- 15: coil size sweep ----
Ls = nom.L*[0.33 0.5 0.67 1 1.33]; Is = [3 4 5 6 7 8]; Vs = [9 12 14.5];
cs = {};
for a = 1:numel(Ls)
  for b = 1:numel(Is)
    for c = 1:numel(Vs)
      cs{end+1} = struct('L',Ls(a),'Isat',Is(b), ...
          'Ithresh',(nom.Ithresh/nom.Isat)*Is(b),'Vbat',Vs(c)); %#ok<SAGROW>
    end
  end
end
tests{end+1} = mk(15,'Coil size sweep (L, Isat)','coil',cs);

% ---- 16: threshold sweep (bonus) ----
ts = {};
for th = [4 5 5.4 6 6.2 6.5 7]
  for V = [9 14.5]
    ts{end+1} = struct('Vbat',V,'Ithresh',th); %#ok<SAGROW>
  end
end
tests{end+1} = mk(16,'Bonus: switch-off threshold sweep','thresh',ts);

% ---- 17: available vs required voltage (open gap, so the coil shows its full voltage) ----
mr = {};
for rp = [1000 3000 6000 9000]
  for V = [9 14.5]
    r = struct('Vbat',V,'rpm',rp,'Vbd',100e3);
    if rp == 1000, r.stop = 70e-3; end
    mr{end+1} = r; %#ok<SAGROW>
  end
end
tests{end+1} = mk(17,'Voltage margin vs engine map','margin',mr);

% ---- 18: electrode wear (gap sweep); required Vbd and arc resistance scale with gap ----
gp = {};
for g = 0.7:0.1:1.2
  gp{end+1} = struct('Vbat',9,'gap',g,'Vbd',nom.Vbd*g/0.7,'Rarc',nom.Rarc*g/0.7); %#ok<SAGROW>
end
tests{end+1} = mk(18,'Gap sweep 0.7-1.2 mm (plug wear)','gap',gp);

% ---- 19: fouled plug (shunt resistance across gap) ----
fp = {};
for Rs = [1e7 3e6 1e6 5e5 2e5 1e5]
  fp{end+1} = struct('Vbat',9,'Rshunt',Rs); %#ok<SAGROW>
end
tests{end+1} = mk(19,'Fouled plug (shunt 10 Mohm to 100 kohm)','foul',fp);

% ---- 20-21: open secondary / shorted plug ----
tests{end+1} = mk(20,'Open secondary (no breakdown)','open',{ ...
    struct('Vbat',9,'Vbd',100e3), struct('Vbat',14.5,'Vbd',100e3), struct('Vbat',16,'Vbd',100e3)});
tests{end+1} = mk(21,'Shorted plug','safe',{ ...
    struct('Vbat',14.5,'Vbd',500,'Rarc',50), struct('Vbat',16,'Vbd',500,'Rarc',50)});

% ---- 22: switch stress (highest spark rate) ----
sw = {};
for V = [6 9 12 14.5 16]
  sw{end+1} = struct('Vbat',V,'rpm',6000); %#ok<SAGROW>
end
tests{end+1} = mk(22,'Switch stress (peak V, dissipation)','switch',sw);

% ---- 23-24: battery extremes and harness resistance ----
tests{end+1} = mk(23,'Battery extremes 5/7/18/24 V','safe',{ ...
    struct('Vbat',5), struct('Vbat',7), struct('Vbat',18), struct('Vbat',24)});
tests{end+1} = mk(24,'Harness resistance +0.1 / +0.3 ohm, 9 V','spec',{ ...
    struct('Vbat',9,'Rbat',nom.Rbat+0.1), struct('Vbat',9,'Rbat',nom.Rbat+0.3)});

% ---- 25: efficiency ----
tests{end+1} = mk(25,'Efficiency (arc energy / battery energy)','eff',{ ...
    struct('Vbat',9), struct('Vbat',12), struct('Vbat',14.5)});

% ---- 26: high-rpm dwell window ----
tests{end+1} = mk(26,'High-rpm dwell window','window',{ ...
    struct('Vbat',7 ,'rpm',6000), struct('Vbat',9,'rpm',6000), ...
    struct('Vbat',9 ,'rpm',8000), struct('Vbat',12,'rpm',8000), struct('Vbat',14.5,'rpm',8000)});

% ---- 27-33: crank signal tests (standalone, 60-2 wheel) ----
tests{end+1} = mk(27,'Crank: nominal 3000 rpm','crank',{struct('rpm0',3000,'rpm1',3000,'fault','none')});
tests{end+1} = mk(28,'Crank: cranking start 200 to 400 rpm','crank',{struct('rpm0',200,'rpm1',400,'fault','none')});
tests{end+1} = mk(29,'Crank: acceleration 3000 to 6000 rpm','crank',{struct('rpm0',3000,'rpm1',6000,'fault','none')});
tests{end+1} = mk(30,'Crank: tooth jitter (1% of period)','crank',{struct('rpm0',3000,'rpm1',3000,'fault','jitter')});
tests{end+1} = mk(31,'Crank: noise teeth (10% of teeth)','crank',{struct('rpm0',3000,'rpm1',3000,'fault','noise')});
tests{end+1} = mk(32,'Crank: single missing tooth','crank',{struct('rpm0',3000,'rpm1',3000,'fault','missing')});
tests{end+1} = mk(33,'Crank: 5-tooth dropout (fail-safe)','crank',{struct('rpm0',3000,'rpm1',3000,'fault','dropout')});

% ---- 34: fixed-dwell baseline, derived from the engine (see BASELINE block in section 1) ----
% Open-loop dwell that reaches the full-load current at 9 V; no current limit. Used only as the comparison reference.
bl = {};
for V = [9 12 14.5 16]
  bl{end+1} = struct('Vbat',V,'L',base.L,'Isat',base.Isat,'fixedDwell',base.td); %#ok<SAGROW>
end
tests{end+1} = mk(34,'Baseline: fixed-dwell coil (reference)','base',bl);

% ---- 35: coil size / weight estimate vs the reference coil in cfg.ref ----
% Uses the worst peak current of the final design over the normal battery range.
sz = {};
for V = [9 12 14.5 16]
  sz{end+1} = struct('Vbat',V); %#ok<SAGROW>
end
tests{end+1} = mk(35,'Coil size/weight vs reference coil (estimate)','size',sz);

% ---- 36-45: FULL-SYSTEM tests (trigger + MAP + TPS + ECT + IAT + enable; controller in its full mode) ----
% Spark angle error = controller's own crank-angle error at the last spark (ign_diag.errDeg).
S = @(varargin) struct(varargin{:});
tests{end+1} = mk(36,'Sys: nominal 3000 rpm, MAP 60, 12 V (+1500 rpm)','sys',{S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), S('Vbat',12,'rpm',1500,'MAP',40,'TPS',10,'stop',0.30)});
g = {};
for vb = [12 9]
 for rp = [1500 3000 6000 9000]
  for mp = [40 100]
    g{end+1} = S('Vbat',vb,'rpm',rp,'MAP',mp,'TPS',mp/2,'stop',0.20); %#ok<SAGROW>
  end
 end
end
tests{end+1} = mk(37,'Sys: speed x load grid (4 rpm x 2 MAP x 12/9 V)','sys',g);
tests{end+1} = mk(38,'Sys: low battery 7 V at 8000 rpm (no missed sparks)','sysfill',{ ...
    S('Vbat',7,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15), S('Vbat',9,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15), ...
    S('Vbat',7,'rpm',10000,'MAP',100,'TPS',80,'stop',0.15), S('Vbat',9,'rpm',10000,'MAP',100,'TPS',80,'stop',0.15)});
tests{end+1} = mk(39,'Sys: temperature trims (ECT -20/120 C, IAT 60 C)','sys',{ ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'ECT',-20,'stop',0.20), S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'ECT',120,'stop',0.20), ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'IAT',60,'stop',0.20), ...
    S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'ECT',-20,'stop',0.20), S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'ECT',120,'stop',0.20), ...
    S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'IAT',60,'stop',0.20)});
tests{end+1} = mk(40,'Sys: idle spark control (1100/1450/1800 rpm, TPS 1%)','sys',{ ...
    S('Vbat',12,'rpm',1100,'MAP',35,'TPS',1,'stop',0.30), S('Vbat',12,'rpm',1450,'MAP',35,'TPS',1,'stop',0.30), ...
    S('Vbat',12,'rpm',1800,'MAP',35,'TPS',1,'stop',0.30), ...
    S('Vbat',9,'rpm',1100,'MAP',35,'TPS',1,'stop',0.30), S('Vbat',9,'rpm',1450,'MAP',35,'TPS',1,'stop',0.30), ...
    S('Vbat',9,'rpm',1800,'MAP',35,'TPS',1,'stop',0.30)});
tests{end+1} = mk(41,'Sys: cranking 250 rpm, 8 V (fixed advance)','syscrank',{S('Vbat',8,'rpm',250,'MAP',100,'TPS',0,'stop',0.80), S('Vbat',9,'rpm',300,'MAP',100,'TPS',0,'stop',0.60)});
tests{end+1} = mk(42,'Sys: ignition disabled (kill / side-stand)','sysno',{S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'enable',0,'stop',0.20), S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'enable',0,'stop',0.20)});
tests{end+1} = mk(43,'Sys: rev limiter (11500 rpm, spark cut)','sysno',{S('Vbat',12,'rpm',11500,'MAP',100,'TPS',100,'stop',0.10), S('Vbat',14.5,'rpm',12000,'MAP',100,'TPS',100,'stop',0.10)});
tests{end+1} = mk(44,'Sys: crank signal lost -> limp-home','syslimp',{ ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.60,'trigFault','lost','hook',S('syncLossT',0.05)), ...
    S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'stop',0.40,'trigFault','lost','hook',S('syncLossT',0.05))});
tests{end+1} = mk(45,'Sys: coil +10% L -> dwell trim learns (angle error)','sys',{ ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'L',nom.L*1.10,'stop',0.60), ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'L',nom.L*0.90,'stop',0.60)});

% ---- 46-50: more full-system Simulink tests ----
tests{end+1} = mk(46,'Sys: voltage-demand current (MAP 30/60/100, less energy at part load)','sysdemand',{ ...
    S('Vbat',12,'rpm',3000,'MAP',30,'TPS',10,'stop',0.20), S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), ...
    S('Vbat',12,'rpm',3000,'MAP',100,'TPS',60,'stop',0.20), ...
    S('Vbat',12,'rpm',6000,'MAP',30,'TPS',10,'stop',0.20), S('Vbat',12,'rpm',6000,'MAP',60,'TPS',30,'stop',0.20), ...
    S('Vbat',12,'rpm',6000,'MAP',100,'TPS',80,'stop',0.20)});
tests{end+1} = mk(47,'Sys: dwell table + learning vs RL-formula dwell','syscmp',{ ...
    S('Vbat',7,'rpm',6000,'MAP',100,'TPS',80,'stop',0.40), S('Vbat',7,'rpm',6000,'MAP',100,'TPS',80,'stop',0.40,'hook',S('useDwellTable',false)), ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.40), S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.40,'hook',S('useDwellTable',false)), ...
    S('Vbat',9,'rpm',8000,'MAP',100,'TPS',80,'stop',0.40), S('Vbat',9,'rpm',8000,'MAP',100,'TPS',80,'stop',0.40,'hook',S('useDwellTable',false)), ...
    S('Vbat',14.5,'rpm',1500,'MAP',40,'TPS',10,'stop',0.40), S('Vbat',14.5,'rpm',1500,'MAP',40,'TPS',10,'stop',0.40,'hook',S('useDwellTable',false))});
tests{end+1} = mk(48,'Sys: sense stuck at 0 A in full mode (plausibility cut-off)','syssafe',{ ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stuck',1,'stop',0.20), S('Vbat',14.5,'rpm',6000,'MAP',100,'TPS',60,'stuck',1,'stop',0.20)});
tests{end+1} = mk(49,'Sys: battery extremes 5/7/18/24 V in full mode','syssafe',{ ...
    S('Vbat',5,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), S('Vbat',7,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), ...
    S('Vbat',18,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), S('Vbat',24,'rpm',3000,'MAP',60,'TPS',20,'stop',0.20), ...
    S('Vbat',5,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15), S('Vbat',7,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15), ...
    S('Vbat',18,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15), S('Vbat',24,'rpm',8000,'MAP',100,'TPS',80,'stop',0.15)});
tests{end+1} = mk(50,'Sys: tooth-edge timing jitter (5% of tooth period)','sys',{ ...
    S('Vbat',12,'rpm',3000,'MAP',60,'TPS',20,'stop',0.30,'angTol',2.5,'hook',S('edgeJitter',0.05/3000)), ...
    S('Vbat',12,'rpm',6000,'MAP',100,'TPS',60,'stop',0.30,'angTol',2.5,'hook',S('edgeJitter',0.05/6000)), ...
    S('Vbat',12,'rpm',1500,'MAP',40,'TPS',10,'stop',0.40,'angTol',2.5,'hook',S('edgeJitter',0.05/1500)), ...
    S('Vbat',12,'rpm',9000,'MAP',100,'TPS',80,'stop',0.20,'angTol',2.5,'hook',S('edgeJitter',0.05/9000))});

% ---- 51-62: controller UNIT tests (standalone: generated 60-2 signal + optional mini RL coil, no Simulink) ----
tests{end+1} = mk(51,'Unit: spark map sane (5..45 deg, light load >= full load)','unit',{S('kind','map')});
tests{end+1} = mk(52,'Unit: ECT / IAT trims (cold more, hot less advance)','unit',{S('kind','temp')});
tests{end+1} = mk(53,'Unit: idle spark control (low rpm +, high rpm -)','unit',{S('kind','idle')});
tests{end+1} = mk(54,'Unit: cranking advance (hook crankAdv = 7 deg)','unit',{S('kind','crank')});
tests{end+1} = mk(55,'Unit: knock retard and recovery','unit',{S('kind','knock')});
tests{end+1} = mk(56,'Unit: repeated misfires -> limp-home advance cap','unit',{S('kind','limp')});
tests{end+1} = mk(57,'Unit: ignition enable and rev limiter cut the spark','unit',{S('kind','cut')});
tests{end+1} = mk(58,'Unit: under-voltage lockout in full mode','unit',{S('kind','uvlo')});
tests{end+1} = mk(59,'Unit: cam signal halves the sparks (no wasted spark)','unit',{S('kind','cam')});
tests{end+1} = mk(60,'Unit: spark angle accuracy, accelerating 2000-6000 rpm','unit',{S('kind','angle','r0',2000,'r1',6000,'Vbat',12,'nRev',30), S('kind','angle','r0',6000,'r1',2000,'Vbat',12,'nRev',30)});
tests{end+1} = mk(61,'Unit: spark angle accuracy, 8000 rpm at 9 V (dwell-limited)','unit',{S('kind','angle','r0',8000,'r1',8000,'Vbat',9,'nRev',40), S('kind','angle','r0',10000,'r1',10000,'Vbat',9,'nRev',40)});
tests{end+1} = mk(62,'Unit: dwell table + learning beats RL-formula dwell (9 V, 6000 rpm)','unit',{S('kind','dwellcmp','r0',6000,'r1',6000,'Vbat',9,'nRev',60), S('kind','dwellcmp','r0',3000,'r1',3000,'Vbat',12,'nRev',60)});

% ---- 63: supply load-dump level (ISO 16750-2 pulse 5 is 35 V or more on a 12 V system; here a steady 35 V stress, safe state only) ----
tests{end+1} = mk(63,'Supply: load-dump level 35 V (safe state)','safe',{struct('Vbat',35)});

% ---- 64-71: controller extensions (no Simulink): ML sensor monitor, learned knock map, tip-in, ECT x load trim, persistence ----
tests{end+1} = mk(64,'ML monitor: healthy runs raise no alarm','ml',{S('kind','t64')});
tests{end+1} = mk(65,'ML monitor: MAP offset / gain / noise / stuck detected','ml',{S('kind','t65')});
tests{end+1} = mk(66,'ML monitor: TPS offset / stuck detected and attributed','ml',{S('kind','t66')});
tests{end+1} = mk(67,'ML monitor in the loop: mlAct keeps advance near healthy under a MAP fault','ml',{S('kind','t67')});
tests{end+1} = mk(68,'Learned knock map: stays after knock stops, then recovers','ml',{S('kind','t68')});
tests{end+1} = mk(69,'Tip-in retard: throttle step -> temporary retard that decays','ml',{S('kind','t69')});
tests{end+1} = mk(70,'ECT x load trim: cold advance scaled by load','ml',{S('kind','t70')});
tests{end+1} = mk(71,'Learned-table persistence: reload and signature check','ml',{S('kind','t71')});
% ---- 72-87: gap tests (ign_wrap, sensor/cam/knock/Vbat faults, ML held-out); no Simulink ----
tests{end+1} = mk(72,'Gap: ign_wrap mux order (12-input and legacy 10-input) equals direct ign_ctrl','ml',{S('kind','g1')});
tests{end+1} = mk(73,'Gap: restart / reset gives identical results without clearing','ml',{S('kind','g2')});
tests{end+1} = mk(74,'Gap: out-of-range / NaN MAP, TPS, ECT, IAT keep advance finite and inside limits','ml',{S('kind','g3')});
tests{end+1} = mk(75,'Gap: cam stuck LOW must not silence the ignition (fire every TDC + limp-home)','ml',{S('kind','g4')});
tests{end+1} = mk(76,'Gap: cam stuck HIGH, ignition continues','ml',{S('kind','g5')});
tests{end+1} = mk(77,'Gap: cam dropout for 5 revolutions, sparks resume','ml',{S('kind','g6')});
tests{end+1} = mk(78,'Gap: knock sensor stuck high, retard bounded and recovers','ml',{S('kind','g7')});
tests{end+1} = mk(79,'Gap: battery sag 12 -> 6.5 V and 4 V dip, ignition resumes','ml',{S('kind','g8')});
tests{end+1} = mk(80,'Gap: NaN on Ipri / Vbat / rpm / trigger, gate stays 0/1 and recovers','ml',{S('kind','g9')});
tests{end+1} = mk(81,'Gap: call period slower than cal.Ts raises ign_ctrl:samplePeriod warning (the warning printed here is expected)','ml',{S('kind','g10')});
tests{end+1} = mk(82,'Gap: gate sequence is deterministic','ml',{S('kind','g11')});
tests{end+1} = mk(83,'Gap: ML monitor extra fault types on held-out profiles','ml',{S('kind','g12')});
tests{end+1} = mk(84,'Gap: ML monitor healthy soak on held-out profiles, no false alarms','ml',{S('kind','g13')});
tests{end+1} = mk(85,'Gap: ML monitor fault starting during a throttle transient','ml',{S('kind','g14')});
tests{end+1} = mk(86,'Gap: ML monitor with mlAct reduces spark-advance error of a MAP fault','ml',{S('kind','g15')});
tests{end+1} = mk(87,'Gap: tuned ml_tuned.mat settings in range, zero false alarms held-out','ml',{S('kind','g16')});
tests{end+1} = mk(88,'Gap: model wiring/config matches ign_wrap (Mux order, sample times, solver step)','ml',{S('kind','g17')});
tests{end+1} = mk(89,'Gap: single-sensor fault injection possible (distinct fault parameter per sensor)','ml',{S('kind','g18')});

%% ===================== 3. RUN =====================
ids   = cellfun(@(x) x.id, tests);
tests = tests(ismember(ids, cfg.runTests));
if any(~ismember(cellfun(@(x) x.type, tests, 'UniformOutput', false), {'crank','unit','ml'}))
    preflight(cfg);          % checks model file, logged signals and variable names
end
rowsS = {}; rowsR = {};
varS = {'ID','Test','Req_ID','Standard_Ref','Func_Class','Ipk_max_A','E_min_mJ','Tspark_min_ms','Tcharge_max_ms','Result','Detail'};
varR = {'ID','Run','Vbat','rpm','Ipk_A','E_mJ','Tspark_ms','Tcharge_ms','Vsec_pk_V','Efficiency','Epri_mJ','Vsw_V','L_H','Rarc_ohm','gain','OK','Result','Detail'};
nSim = 0;
for i = 1:numel(tests)
    if ~ismember(tests{i}.type,{'crank','unit','ml'}), nSim = nSim + numel(tests{i}.runs); end
end
fprintf('\n=== TEST REPORT HEADER ===\n  date      : %s\n  MATLAB    : %s\n  model     : %s\n  controller: %s\n  suite     : run_all_tests v8 (%d tests selected)\n\n', ...
    datestr(now,'yyyy-mm-dd HH:MM'), version, cfg.model, which('ign_ctrl.m'), numel(tests));
fprintf('\nRunning %d tests (%d simulations, about %.0f s)...\n\n', numel(tests), nSim, 3.5*nSim);
for i = 1:numel(tests)
    T = tests{i};
    fprintf('Test %2d: %-46s ', T.id, T.name);
    tic;

    skipT = ismember(T.id, [44 45 47 50]) && ~strcmp(cfg.sysFmt.trig, 'ts');
    if skipT
        result = 'SKIP';  detail = 'needs a real 60-2 trigger: make Trigger a From Workspace block and set cfg.sysFmt.trig = ''ts''';
        Ipk = NaN; Emin = NaN; Tmin = NaN; Tch = NaN; R = [];
    elseif ismember(T.type, {'crank','unit','ml'})
        if strcmp(T.type,'crank')
            [result, detail] = runCrank(T, spec);
        elseif strcmp(T.type,'unit')
            [result, detail] = runUnit(T, spec);
        else
            [result, detail] = runMl(T);
        end
        Ipk = NaN; Emin = NaN; Tmin = NaN; Tch = NaN; R = [];
    else
        R = runTest(T, nom, cfg, spec, eng);
        switch T.type
            case 'coil',   [result, detail] = coilSummary(R, T, nom, spec);
            case 'thresh', [result, detail] = threshSummary(R, T);
            case 'margin', [result, detail] = marginSummary(R, T, spec, eng);
            case 'gap',    [result, detail] = gapSummary(R, T, spec);
            case 'foul',   [result, detail] = foulSummary(R, T, spec);
            case 'eff',    [result, detail] = effSummary(R, T);
            case 'base',   [result, detail] = baseSummary(R, T, spec);
            case 'sysdemand', [result, detail] = demandSummary(R, T, spec, nom);
            case 'syscmp',    [result, detail] = cmpSummary(R, T);
            case 'size',   [result, detail] = sizeSummary(R, T, nom, cfg);
            otherwise      % spec, safe, open, switch, window
                ok = [R.ok];
                result = ternary(all(ok),'PASS','FAIL');
                detail = sprintf('%d/%d runs ok', sum(ok), numel(ok));
                if strcmp(T.type,'spec') && ~all(ok)
                    detail = [detail sprintf(' (energy low: %d, duration short: %d, current high: %d)', ...
                        sum([R.E] < spec.Emin), sum([R.Tarc] < spec.Tmin), sum([R.Ipk] > spec.Imax))];
                end
                if strncmp(T.type,'sys',3)
                    detail = [detail sprintf(' | adv %s deg, angle err %s deg, sparks %s, limp %s', ...
                        mat2str([R.adv],3), mat2str([R.errDeg],2), mat2str([R.nSp]), mat2str([R.limp]))];
                end
                if strcmp(T.type,'safe')
                    detail = [detail sprintf(', spark in %d/%d', ...
                        sum([R.E] >= spec.Emin & [R.Tarc] >= spec.Tmin), numel(R))];
                elseif strcmp(T.type,'switch')
                    detail = [detail sprintf(', Vsw max %.0f V, Psw max %.2f W', ...
                        max([R.Vsw]), max([R.Psw]))];
                elseif strcmp(T.type,'open')
                    if isempty(cfg.sig.Vsw), vtag = 'estimated switch voltage (measure it to confirm)'; else, vtag = 'measured switch voltage'; end
                    detail = [detail sprintf(', Vsec peak %.1f kV, %s %.0f V', ...
                        max([R.Vpk])/1e3, vtag, max([R.Vsw]))];
                elseif strcmp(T.type,'window')
                    detail = [detail sprintf(', Tcharge max %.2f ms', max([R.tch])*1e3)];
                end
        end
        Ipk = max([R.Ipk]); Emin = min([R.E])*1e3;
        Tmin = min([R.Tarc])*1e3; Tch = max([R.tch])*1e3;

        for k = 1:numel(R)
            rowsR(end+1,:) = {T.id, k, R(k).Vbat, R(k).rpm, R(k).Ipk, R(k).E*1e3, ...
                R(k).Tarc*1e3, R(k).tch*1e3, R(k).Vpk, R(k).eff, 1e3*R(k).E/max(R(k).eff,eps), R(k).Vsw, ...
                R(k).L, R(k).Rarc, R(k).gain, R(k).ok, string(result), string(detail)}; %#ok<SAGROW>
        end
    end

    if isempty(R)    % tests with no Simulink run (crank/unit/ml/gap/skipped): still write one row so every test ID is in test_all_runs.csv
        rowsR(end+1,:) = {T.id, 1, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, double(strcmp(result,'PASS')), string(result), string(detail)}; %#ok<SAGROW>
    end

    [tr_req, tr_ref, tr_cls] = traceInfo(T.id);
    rowsS(end+1,:) = {T.id, string(T.name), string(tr_req), string(tr_ref), string(tr_cls), Ipk, Emin, Tmin, Tch, string(result), string(detail)}; %#ok<SAGROW>
    fprintf('%s  (%.1f s)\n', result, toc);

    % save after every test so a disconnect or timeout never loses finished results
    writetable(cell2table(rowsS, 'VariableNames', varS), 'test_result_v8.csv');
    if ~isempty(rowsR)
        writetable(cell2table(rowsR, 'VariableNames', varR), 'test_all_runs.csv');
    end
end

%% ===================== 4. REPORT =====================
summary = cell2table(rowsS, 'VariableNames', varS);
fprintf('\n'); disp(summary);
writetable(summary,'test_result_v8.csv');
if ~isempty(rowsR)
    allRuns = cell2table(rowsR, 'VariableNames', varR);
    writetable(allRuns,'test_all_runs.csv');
end

writeTrace(summary);
nFail = sum(summary.Result == "FAIL");
fprintf('\n%d tests, %d failed. Saved test_result_v8.csv (and test_all_runs.csv)\n', ...
        height(summary), nFail);

% Sanity check: test 2 vs the slide numbers. UPDATE 28 mJ / 1.07 ms to your new run's values
% (the coil changed, so the old slide values no longer apply).
slideE = 37.6;  slideT = 1.455;
if any(summary.ID == 2)
    r2 = summary(summary.ID==2,:);
    if abs(r2.E_min_mJ-slideE)/slideE > 0.10 || abs(r2.Tspark_min_ms-slideT)/slideT > 0.10
        warning(['Test 2 does not reproduce the slide values (%.0f mJ / %.2f ms): got %.1f mJ / %.3f ms. ' ...
                 'Update the slides or slideE/slideT in this script.'], slideE, slideT, r2.E_min_mJ, r2.Tspark_min_ms);
    end
end

assignin('base','test_summary',summary);
if exist('allRuns','var'), assignin('base','test_all_runs',allRuns); end
end

%% ===================== LOCAL FUNCTIONS =====================
% ---------------- requirements traceability (public standards + project spec) ----------------
function D = traceDefs()
    % {ReqID, requirement, source, tests}. Sources are PUBLIC standards or the project spec. Numeric limits of ISO 16750 are
    % not taken from the standard text (not available here): check them against your copy and edit spec.* above.
    D = {
     'R-E01','Spark energy >= spec.Emin over 9-16 V','ISO 6518-2 (discharge energy) + project spec',[1:4 6:8 12 18 24 36 37 45 47 50 60 61];
     'R-E02','Spark duration >= spec.Tmin','ISO 6518-2 (discharge duration) + project spec',[1:4 6:8 12 18 24 36 37 45 50];
     'R-E03','Peak primary current <= coil Isat','ISO 6518-2 (peak primary current) + coil datasheet',[1:8 12 13 14 21 23 26 38 48 49 63];
     'R-E04','Charge (dwell) time within limit and within one revolution','ISO 6518-2 (dwell time)',[5 13 14 26 38 47 61 62];
     'R-V01','Available secondary voltage >= 1.2 x required (engine map), open secondary safe','ISO 6518-2 (secondary voltage)',[17 18 19 20];
     'R-V02','Switch voltage and dissipation within derated limit','ISO 6518-2 (peak primary voltage) + derating',[22];
     'R-S01','Function over the operating supply range (9-16 V)','ISO 16750-2 (operating voltage range)',[1:4 8 24 25 26];
     'R-S02','Cranking / starting voltage dip: safe, spark when possible','ISO 16750-2 (starting profile)',[5 28 41 49];
     'R-S03','Over-voltage, jump-start and load-dump level: safe state, no damage','ISO 16750-2 (over-voltage, jump start, load dump)',[4 23 49 63];
     'R-S04','Under-voltage: lockout, no over-current','ISO 16750-2 (voltage decrease) ',[13 23 49 58];
     'R-T01','Cold and hot coil resistance (-20 / 120 C, trims at -20 / 120 C ECT)','ISO 16750-4 (temperature)',[9 10 39];
     'R-T02','Component tolerance, plug wear and fouling','project spec (robustness)',[11 12 18 19 24];
     'R-F01','Fault handling: sensor faults, open/short plug, signal loss, misfire -> safe state / limp-home','ISO 26262-style safe-state concept',[11 13 14 20 21 33 44 48 56 65 66 67];
     'R-C01','Crank signal decoding, sync, noise and dropout handling (60-2)','project spec',[27:33 44 50];
     'R-P01','Spark timing accuracy (angle error) incl. acceleration and jitter','project spec',[36 37 45 47 50 60 61 62];
     'R-P02','Energy saving vs fixed-dwell baseline and coil size','project spec (comparison)',[15 25 34 35 46];
     'R-N01','Engine-conformity: spark map, trims, idle, cranking, knock, enable, rev limit, cam, voltage-demand','project spec (engine model)',[36:46 51:59 69 70];
     'R-M01','ML sensor monitor, learned knock map, tip-in retard, ECT x load trim, table persistence','project spec (controller extensions)',[64:71];
 'R-G01','Wrapper input order, cam/knock/sensor/battery faults, NaN inputs, held-out ML monitor (gap tests; 75 is a probe expected to expose a hole)','project spec (gap analysis)',[72:89];
     'R-X01','EMC / ISO 7637 transients, reverse polarity, ripple','NOT covered by this model (needs hardware)',[]};
end

function [req, ref, cls] = traceInfo(id)
    D = traceDefs();  req = '';  ref = '';
    for q = 1:size(D,1)
        if ismember(id, D{q,4}), req = [req D{q,1} ' ']; ref = [ref D{q,3} '; ']; end %#ok<AGROW>
    end
    req = strtrim(req);
    % functional status in the ISO 16750 sense: A = full function required, B = may deviate during the stress,
    % C = fail-safe / no spark is the correct result, I = information only
    B = [5 9 10 19 23 26 28 38 41 49];  C = [13 14 20 21 33 42 43 44 48 56 57 58 63];  Iq = [15 16 22 25 34 35];
    if ismember(id, C), cls = 'C'; elseif ismember(id, B), cls = 'B'; elseif ismember(id, Iq), cls = 'I'; else, cls = 'A'; end
end

function writeTrace(summary)
    D = traceDefs();  rows = cell(size(D,1), 6);
    for q = 1:size(D,1)
        ids = D{q,4};  m = ismember(summary.ID, ids);
        res = summary.Result(m);
        rows(q,:) = {D{q,1}, D{q,2}, D{q,3}, strjoin(string(ids), ' '), ...
            sprintf('%d run / %d pass / %d fail / %d info', sum(m), sum(res=="PASS"), sum(res=="FAIL"), sum(res=="INFO")), ...
            ternary(isempty(ids), 'NOT COVERED', ternary(any(res=="FAIL"), 'FAIL', ternary(any(res=="SKIP"), 'PARTIAL', ternary(any(m), 'OK', 'NOT RUN'))))};
    end
    T = cell2table(rows, 'VariableNames', {'Req_ID','Requirement','Source','Tests','Counts','Status'});
    writetable(T, 'requirements_trace.csv');
    fprintf('\nRequirements traceability saved to requirements_trace.csv\n'); disp(T(:, {'Req_ID','Counts','Status'}));
end

function T = mk(id, name, type, runs)
    T = struct('id',id,'name',name,'type',type,'runs',{runs});
end

function out = ternary(c,a,b)
    if c, out = a; else, out = b; end
end

% ---------------- read nominal values from the model / controller ----------------
function [nom, cfg, spec] = readFromModel(nom, cfg, spec)
    fprintf('\nReading nominal values from model "%s"\n', cfg.model);
    if ~exist([cfg.model '.slx'],'file') && ~exist([cfg.model '.mdl'],'file')
        fprintf('  [!] model file not found, keeping typed defaults.\n'); return;
    end
    load_system(cfg.model);

    % --- circuit block values ---
    blkKeys = {'Rpri','Rbat','Rarc','Rshunt'};
    for j = 1:numel(blkKeys)
        k = blkKeys{j}; b = cfg.blk.(k);
        v = getNum(b{1}, b{2});
        if isfinite(v)
            nom.(k) = v / b{3};
            fprintf('  [model] %-7s = %-10.4g (%s : %s)\n', k, nom.(k), b{1}, b{2});
        else
            fprintf('  [default] %-7s = %-10.4g (could not read %s : %s)\n', k, nom.(k), b{1}, b{2});
        end
    end

    % --- coil: magnetizing L, saturated L, saturation flux ---
    c = cfg.coil;
    Leq = getNum(c.path,'Leq');
    if isfinite(Leq) && Leq >= 0
        cfg.coil.Lleak = Leq; c.Lleak = Leq;
        fprintf('  [model] coil leakage Leq = %.4g mH\n', Leq*1e3);
    else
        fprintf('  [default] coil leakage = %.4g mH (could not read Leq on %s)\n', c.Lleak*1e3, c.path);
    end
    for pn = {'N','n','turns_ratio','Ratio'}
        v = getNum(c.path, pn{1});
        if isfinite(v) && v > 0
            if v < 1, v = 1/v; end
            spec.nTurns = v;
            fprintf('  [model] turns ratio = %g (%s : %s)\n', v, c.path, pn{1}); break
        end
    end
    try
        sb = find_system(cfg.model, 'LookUnderMasks','all', 'FollowLinks','on', 'RegExp','on', 'Ron','.');
        for q = 1:numel(sb)
            v = getNum(sb{q}, 'Ron');
            if isfinite(v) && v > 0 && v < 10
                spec.Ron = v; fprintf('  [model] switch Ron = %g ohm (%s)\n', v, sb{q}); break
            end
        end
    catch
    end
    Lm = getNum(c.path,'L'); Ls = getNum(c.path,'L_sat'); ph = getNum(c.path,'magnetic_flux_sat');
    if all(isfinite([Lm Ls ph])) && Lm > 0
        cfg.coil.Lm0 = Lm; cfg.coil.Lsat0 = Ls; cfg.coil.phi0 = ph;
        cfg.coil.Isat0 = ph / Lm;
        nom.L    = Lm + c.Lleak;
        nom.Isat = cfg.coil.Isat0;
        fprintf('  [model] coil Lm = %.4g mH, Lsat = %.4g mH, flux_sat = %.4g Wb -> Isat = %.2f A, total L = %.4g mH\n', ...
            Lm*1e3, Ls*1e3, ph, nom.Isat, nom.L*1e3);
        if abs(cfg.coil.Isat0 - 7) > 0.05
            fprintf('  [!] Saved model Isat = %.2f A, expected 7 A. Set magnetic_flux_sat = L*7 in the model and save it.\n', cfg.coil.Isat0);
        end
    else
        fprintf('  [default] coil values (could not read L / L_sat / magnetic_flux_sat on %s)\n', c.path);
    end

    % --- workspace variables the model reads (Vbat, rpm) ---
    for nm = {'Vbat','rpm'}
        try
            nom.(nm{1}) = double(evalin('base', [cfg.var.(nm{1}) '(1)']));
            fprintf('  [workspace] %-5s = %g\n', nm{1}, nom.(nm{1}));
        catch
            fprintf('  [default] %-5s = %g (variable not in base workspace)\n', nm{1}, nom.(nm{1}));
        end
    end

    % --- plant values the controller needs (Ltot, Rtot), scanned from the circuit once ---
    try
        sc = ign_ctrl('scan', cfg.model, 0, 0);
        if isfield(sc,'Ltot'), cfg.ctrl.Ltot = sc.Ltot; fprintf('  [model] controller Ltot = %.4g mH\n', sc.Ltot*1e3); end
        if isfield(sc,'Rtot'), cfg.ctrl.Rtot = sc.Rtot; fprintf('  [model] controller Rtot = %.4g ohm\n', sc.Rtot); end
        if ~isfield(sc,'Ltot') || ~isfield(sc,'Rtot')
            fprintf('  [default] controller Ltot/Rtot not fully readable, ign_ctrl.m defaults are used for the missing one\n');
        end
    catch
        fprintf('  [default] scan inside ign_ctrl.m failed, ign_ctrl.m defaults are used for Ltot/Rtot\n');
    end

    % --- controller values (only these come from ign_ctrl.m) ---
    try
        txt = fileread(which('ign_ctrl.m'));
        tok = regexp(txt, 'cal\.(\w+)\s*=\s*([^;%\n]+)', 'tokens');
        cal = struct();
        for q = 1:numel(tok)
            v = str2double(tok{q}{2});
            if isnan(v), try, v = double(eval(tok{q}{2})); catch, v = NaN; end, end
            if isscalar(v) && isfinite(v), cal.(tok{q}{1}) = v; end
        end
        if isfield(cal,'Itgt'),      nom.Ithresh = cal.Itgt;           fprintf('  [ign_ctrl] Ithresh = %g A\n', cal.Itgt); end
        if isfield(cal,'Ilimit'),    cfg.ctrl.Ilimit0 = cal.Ilimit;    fprintf('  [ign_ctrl] Ilimit  = %g A\n', cal.Ilimit); end
        if isfield(cal,'tDwellMax'), spec.dwellMax = cal.tDwellMax + 0.2e-3;
                                     fprintf('  [ign_ctrl] tDwellMax = %g ms (dwell limit %.2f ms)\n', cal.tDwellMax*1e3, spec.dwellMax*1e3); end
        if isempty(fieldnames(cal))
            fprintf('  [!] no "cal.<name> = value" lines found in ign_ctrl.m, keeping typed controller defaults.\n');
        end
    catch ME
        fprintf('  [!] could not read ign_ctrl.m (%s), keeping typed controller defaults.\n', ME.message);
    end
    fprintf('Done reading. Check the [model]/[default] lines above.\n');
end

function v = getNum(blk, param)
    % numeric value of a block parameter; resolves workspace variable expressions
    v = NaN;
    try
        s = get_param(blk, param);
        v = str2double(s);
        if isnan(v)
            try, v = double(slResolve(s, blk)); catch, v = double(evalin('base', s)); end
        end
        if ~isscalar(v), v = NaN; end
    catch
    end
end

function x = sigVal(fmt, v, stop)
    if strcmp(fmt, 'ts'), x = tsConst(v, stop); else, x = v; end
end

function ts = tsConst(v, stop)
    ts = setinterpmethod(timeseries([v; v], [0; stop]), 'zoh');
end

function ts = genTrig(rpm, stop, fault)
    % 60-2 crank wheel at constant speed: pulse high for half a tooth period. fault 'lost' = no teeth after 40% of the run.
    Tp = 1/rpm;                                  % tooth period [s] (6 deg at rpm: 6/(6*rpm))
    k  = 1:ceil(stop/Tp);  k = k(~ismember(mod(k,60), [58 59]));
    te = k*Tp;  te = te(te < stop - Tp);
    if strcmp(fault,'lost'), te = te(te < 0.4*stop); end
    tt = [0; reshape([te; te + 0.5*Tp], [], 1)];  vv = [0; repmat([1; 0], numel(te), 1)];
    [tt, iu] = unique(tt);  vv = vv(iu);
    ts = setinterpmethod(timeseries(vv, tt), 'zoh');
end

function m = emptyMetric()
    m = struct('Ipk',NaN,'E',0,'Tarc',0,'tch',0,'Vpk',0,'Vsw',NaN,'Psw',NaN, ...
               'eff',NaN,'Vbat',NaN,'rpm',NaN,'L',NaN,'Rarc',NaN,'gain',NaN,'ok',false, ...
               'nSp',0,'adv',NaN,'errDeg',NaN,'limp',false);
end

% ---------------- preflight check ----------------
function preflight(cfg)
    fprintf('\nPreflight check on model "%s"\n', cfg.model);
    if ~exist([cfg.model '.slx'],'file') && ~exist([cfg.model '.mdl'],'file')
        f = dir('*.slx');
        error('Model "%s" not found in %s.\nModels in this folder: %s\nSet cfg.model to one of these (no extension).', ...
              cfg.model, pwd, strjoin({f.name}, ', '));
    end
    load_system(cfg.model);

    % 1) logged signals
    try
        tw = find_system(cfg.model, 'LookUnderMasks','all', 'BlockType','ToWorkspace');
        names = cellfun(@(b) get_param(b,'VariableName'), tw, 'UniformOutput', false);
        sigs = {cfg.sig.Icoil, cfg.sig.Vsec};
        if isempty(cfg.sig.Isec), sigs{end+1} = cfg.sig.Rgap; else, sigs{end+1} = cfg.sig.Isec; end
        for j = 1:numel(sigs)
            idx = find(strcmp(names, sigs{j}), 1);
            if isempty(idx)
                fprintf('  [!] No To Workspace block writes "%s". Add one (format: Timeseries) or change cfg.sig.\n', sigs{j});
            elseif ~strcmpi(get_param(tw{idx},'SaveFormat'), 'Timeseries')
                fprintf('  [!] To Workspace block for "%s" is not in Timeseries format.\n', sigs{j});
            else
                fprintf('  [ok] signal %s\n', sigs{j});
            end
        end
    catch ME
        fprintf('  (could not inspect logged signals: %s)\n', ME.message);
    end

    % controller hooks and plausibility check
    try
        ctxt = fileread(which('ign_ctrl.m'));
        if contains(ctxt, 'ign_test')
            fprintf('  [ok] ign_ctrl.m contains the test hooks\n');
        else
            fprintf('  [!] ign_ctrl.m is the original file: tests 11, 14, 15, 16 will not work. Use the provided ign_ctrl.m.\n');
        end
        if contains(ctxt, 'kPlaus')
            fprintf('  [ok] ign_ctrl.m contains the sensor plausibility check\n');
        else
            fprintf('  [!] ign_ctrl.m has no sensor plausibility check: Test 14 will fail. Use the final ign_ctrl.m.\n');
        end
    catch
    end

    % 2) variables the model actually reads
    try
        v = Simulink.findVars(cfg.model);
        used = {v.Name};
        for sn = fieldnames(cfg.sys).'
            nm = cfg.sys.(sn{1});
            if ~isempty(nm) && ~ismember(nm, used), fprintf('  [!] Model does not read "%s" (cfg.sys.%s): the full-system tests cannot set it.\n', nm, sn{1}); end
        end
        keys = fieldnames(cfg.var);
        for j = 1:numel(keys)
            nm = cfg.var.(keys{j});
            if isfield(cfg.blk, keys{j})
                b = cfg.blk.(keys{j});
                try
                    get_param(b{1}, b{2});
                    fprintf('  [ok] block parameter %s : %s\n', b{1}, b{2});
                catch
                    fprintf('  [!] Block parameter %s : %s not found (cfg.blk.%s).\n', b{1}, b{2}, keys{j});
                end
            elseif isempty(nm)
                continue
            elseif ismember(nm, used)
                fprintf('  [ok] variable %s\n', nm);
            else
                fprintf('  [!] Model does not read "%s" (cfg.var.%s). Overriding it has no effect, so tests that vary it are meaningless until you wire it in.\n', nm, keys{j});
            end
        end
    catch ME
        fprintf('  (could not inspect variables: %s)\n', ME.message);
    end
    for pn = {'L','L_sat','magnetic_flux_sat'}
        try
            get_param(cfg.coil.path, pn{1});
            fprintf('  [ok] coil parameter %s\n', pn{1});
        catch
            fprintf('  [!] coil parameter %s not found on %s\n', pn{1}, cfg.coil.path);
        end
    end
    fprintf('Preflight done. Fix any [!] lines above, or ignore the ones for hooks you have not added yet.\n\n');
end

% ---------------- coil parameter mapping ----------------
function in = applyCoil(in, p, c)
    % p.L = total primary inductance. Magnetizing L = L - leakage. Saturation flux scales with Lm*Isat,
    % saturated inductance scales with Lm, so the nominal coil reproduces the model exactly.
    Lm   = p.L - c.Lleak;
    phi  = c.phi0  * (Lm*p.Isat) / (c.Lm0*c.Isat0);
    Lsat = c.Lsat0 * Lm / c.Lm0;
    in = in.setBlockParameter(c.path, 'L',                 num2str(Lm,   '%.10g'));
    in = in.setBlockParameter(c.path, 'L_sat',             num2str(Lsat, '%.10g'));
    in = in.setBlockParameter(c.path, 'magnetic_flux_sat', num2str(phi,  '%.10g'));
end

% ---------------- Simulink test runner ----------------
function R = runTest(T, nom, cfg, spec, eng)
    n = numel(T.runs);
    in = repmat(Simulink.SimulationInput(cfg.model), 1, n);
    P  = cell(1,n);  HK = cell(1,n);
    keys = fieldnames(nom);
    for k = 1:n
        r = T.runs{k};
        p = nom;
        f = fieldnames(r);
        for j = 1:numel(f), p.(f{j}) = r.(f{j}); end
        % breakdown voltage follows the engine map with rpm unless the test sets it
        if ~isfield(r,'Vbd')
            p.Vbd = nom.Vbd * vbdRatio(p.rpm, nom.rpm, eng);
            % full-system tests: the plug needs the engine's breakdown voltage at THIS load, not the full-load worst case
            % (the controller sizes the coil current for the engine map, so a fixed 20 kV plug would starve part-load sparks)
            if strncmp(T.type,'sys',3) && isfield(r,'MAP')
                p.Vbd = interp2(eng.rpm, eng.load, eng.Vbd, min(max(p.rpm,eng.rpm(1)),eng.rpm(end)), min(max(r.MAP/100,eng.load(1)),eng.load(end)));
            end
        end
        stop = cfg.stop;
        if isfield(r,'stop'), stop = r.stop; end

        for j = 1:numel(keys)
            key = keys{j};
            if isfield(cfg.blk, key)
                % block-typed values are touched only when this test sets them explicitly
                if isfield(r, key)
                    b = cfg.blk.(key);
                    in(k) = in(k).setBlockParameter(b{1}, b{2}, num2str(p.(key)*b{3}, '%.10g'));
                end
            elseif ~isempty(cfg.var.(key))
                in(k) = in(k).setVariable(cfg.var.(key), p.(key));
            end
        end
        if cfg.coil.always || isfield(r, 'L') || isfield(r, 'Isat')
            in(k) = applyCoil(in(k), p, cfg.coil);
        end
        p.stop = stop;
        % full-system signals (constant timeseries; trigger generated)
        sv = cfg.sysDef;  fs = fieldnames(sv);
        for j = 1:numel(fs), if isfield(r, fs{j}), sv.(fs{j}) = r.(fs{j}); end, end
        isSys = strncmp(T.type, 'sys', 3);
        tf = 'none'; if isfield(r,'trigFault'), tf = r.trigFault; end
        sg = {'rpm', p.rpm; 'map', sv.MAP; 'tps', sv.TPS; 'ect', sv.ECT; 'iat', sv.IAT; 'enable', sv.enable};
        for j = 1:size(sg,1)
            nm = cfg.sys.(sg{j,1});
            if ~isempty(nm), in(k) = in(k).setVariable(nm, sigVal(cfg.sysFmt.(sg{j,1}), sg{j,2}, stop)); end
        end
        if ~isempty(cfg.sys.trig)
            if strcmp(cfg.sysFmt.trig, 'ts')
                if isSys, tr = genTrig(p.rpm, stop, tf); else, tr = tsConst(0, stop); end
            else
                tr = NaN;                                  % no crank signal: controller runs without angle scheduling
            end
            in(k) = in(k).setVariable(cfg.sys.trig, tr);
        end
        p.noAngle = isSys && ~strcmp(cfg.sysFmt.trig, 'ts');   % errDeg cannot be measured without the trigger
        in(k) = in(k).setModelParameter('StopTime', num2str(stop));
        try   % the model has a known algebraic loop; its warning would repeat on every run
            in(k) = in(k).setModelParameter('AlgebraicLoopMsg', 'none');
        catch
        end

        % controller hooks (read by ign_cal in the provided ign_ctrl.m)
        hk = struct();
        hk.scanHW = false;                    % tests give the controller the nominal scanned values, fixed for the whole run
        if ~isempty(cfg.ctrl.Ltot), hk.Ltot = cfg.ctrl.Ltot; end
        if ~isempty(cfg.ctrl.Rtot), hk.Rtot = cfg.ctrl.Rtot; end
        if isfield(r,'Ithresh'), hk.Itgt   = p.Ithresh; end
        if isfield(r,'gain'),    hk.sGain  = p.gain;    end
        if isfield(r,'offset'),  hk.sOff   = p.offset;  end
        if isfield(r,'noise'),   hk.sNoise = p.noise;   end
        if isfield(r,'stuck'),   hk.sStuck = p.stuck;   end
        if strcmp(T.type, 'coil')       % design sweep: controller is re-calibrated for each coil
            hk.Ltot   = p.L;
            hk.Ilimit = cfg.ctrl.Ilimit0 * p.Isat / nom.Isat;
        end
        if strcmp(T.type, 'base')       % fixed-dwell reference: no regulation, no protections
            hk.fixedDwell = p.fixedDwell;
            hk.Ilimit = 100;  hk.kEst = 100;  hk.kPlaus = 0;  hk.IplausMin = 1e9;
            hk.Ltot = p.L;
        end
        P{k} = p;
        if ~isSys, hk.useEngineMaps = false; hk.useAngleSched = false; end   % tests 1-35: controller in v1 mode
        if isfield(r,'hook'), hf = fieldnames(r.hook); for j = 1:numel(hf), hk.(hf{j}) = r.hook.(hf{j}); end, end
        HK{k} = hk;
    end

    cleaner = onCleanup(@clearHooks); %#ok<NASGU>
    R = repmat(emptyMetric(), 1, n);
    for k = 1:n
        setappdata(0, 'ign_test', HK{k});
        if isappdata(0,'ign_diag'),   rmappdata(0,'ign_diag');   end
        if isappdata(0,'ign_health'), rmappdata(0,'ign_health'); end
        try
            out = sim(in(k));
            m = measure(out, cfg, spec, P{k});
            dg = getappdata(0,'ign_diag');   hl = getappdata(0,'ign_health');
            if isstruct(dg), m.adv = dg.adv; m.errDeg = dg.errDeg; end
            if isstruct(hl), m.limp = hl.limp; end
        catch ME
            if k == 1, warning('Test %d run failed: %s', T.id, ME.message); end
            m = emptyMetric();
        end
        m.Vbat = P{k}.Vbat;
        m.rpm  = P{k}.rpm;
        m.L    = P{k}.L;          % diagnostics: parameters of this run (used to explain Monte Carlo failures)
        m.Rarc = P{k}.Rarc;
        m.gain = P{k}.gain;
        m.ok   = judge(T.type, m, P{k}, spec);
        R(k) = m;
    end
end

function clearHooks()
    if isappdata(0, 'ign_test'), rmappdata(0, 'ign_test'); end
end

function r = vbdRatio(rpm, rpm0, eng)
    % engine map at full load (last row), relative to the nominal rpm
    row = eng.Vbd(end, :);
    r = interp1(eng.rpm, row, rpm,  'linear', 'extrap') / ...
        interp1(eng.rpm, row, rpm0, 'linear', 'extrap');
end

function ok = judge(type, m, p, spec)
    fin = isfinite(m.Ipk);
    switch type
        case 'safe'
            ok = fin && m.Ipk <= spec.Imax && m.tch <= spec.dwellMax;
        case 'open'
            ok = fin && m.Ipk <= spec.Imax;   % switch voltage here is an estimate, so it is reported, not judged
        case 'switch'
            ok = fin && m.Ipk <= spec.Imax && m.Vsw <= spec.VswMax && m.Psw <= spec.PswMax;
        case 'window'
            ok = fin && m.Ipk <= spec.Imax && m.tch <= spec.dwellFrac*60/p.rpm && ...
                 (p.Vbat < 9 || (m.E >= spec.Emin && m.Tarc >= spec.Tmin));
        case 'margin'
            ok = fin;                       % judged in marginSummary
        case {'sys','sysfill','syscrank'}
            % the controller lowers the coil current at part load on purpose (voltage-demand dwell), so the energy
            % limit applies at full load (MAP >= 80 kPa); at part load the spark must still exist and be long enough
            fullLoad = ~isfield(p,'MAP') || p.MAP >= 80;
            ok = fin && m.E > 0 && m.Tarc >= spec.Tmin && m.Ipk <= spec.Imax && (m.E >= spec.Emin || ~fullLoad);
            tol = spec.angErrMax; if isfield(p,'angTol'), tol = p.angTol; end
            noAng = isfield(p,'noAngle') && p.noAngle;
            if strcmp(type,'sys') && ~noAng, ok = ok && isfinite(m.errDeg) && abs(m.errDeg) <= tol; end
            if strcmp(type,'sysfill'),  ok = ok && m.nSp >= 0.7*p.stop*p.rpm/60; end      % one spark per rev (wasted spark)
            if strcmp(type,'syscrank'), ok = ok && abs(m.adv - 5) < 0.5; end             % cal.crankAdv
        case 'syssafe'
            ok = fin && m.Ipk <= spec.Imax && m.tch <= spec.dwellMax;
        case {'sysdemand','syscmp'}
            ok = fin;                                                                      % judged in the summary
        case 'sysno'
            ok = fin && m.nSp == 0;                                                        % no spark at all
        case 'syslimp'
            ok = fin && m.limp && m.nSp > 0;                                               % limp entered, still firing
        case {'base','size'}
            ok = fin;                       % reference / estimate only, reported not judged
        otherwise                           % spec, coil, thresh, gap, foul, eff
            ok = fin && m.E >= spec.Emin && m.Tarc >= spec.Tmin && m.Ipk <= spec.Imax;
    end
end

function m = measure(out, cfg, spec, p)
    m = emptyMetric();
    [t,  I ] = uniq(out.(cfg.sig.Icoil));
    [tv, v ] = uniq(out.(cfg.sig.Vsec));
    V  = interp1(tv, v,  t, 'linear', 0);
    if isempty(cfg.sig.Isec)
        % no arc-current sensor: arc current = Vsec / gap resistance (Relay output drives the variable resistor)
        [tr, r] = uniq(out.(cfg.sig.Rgap));
        Rg = interp1(tr, r, t, 'previous', 'extrap');
        Rg(~(Rg > 0)) = Inf;
        Is = V ./ Rg;
        arcOn = Rg < 0.5*max(Rg);          % relay in its arc state
    else
        [ti, i2] = uniq(out.(cfg.sig.Isec));
        Is = interp1(ti, i2, t, 'linear', 0);
        arcOn = true(size(t));
    end

    if any(~isfinite(I)), return; end       % diverged run -> Ipk stays NaN
    m.Ipk = max(I);
    m.Vpk = max(abs(V));

    % charge event = the longest stretch with primary current above the threshold
    chg = I > spec.chargeIthr;
    dc  = diff([0; chg(:); 0]);
    cs0 = find(dc==1);  ce0 = find(dc==-1) - 1;
    m.nSp = numel(cs0);
    cseg = [];
    if ~isempty(cs0)
        [~, kc] = max(t(ce0) - t(cs0));
        cseg  = cs0(kc):ce0(kc);
        m.tch = t(ce0(kc)) - t(cs0(kc));
    end

    % Arc = longest contiguous stretch with secondary current above threshold
    mask = arcOn & abs(Is) > spec.arcIthr;
    d = diff([0; mask(:); 0]);
    s = find(d==1); e = find(d==-1) - 1;
    if ~isempty(s)
        switch spec.arcMode
            case 'first',   ks = 1;
            case 'longest', [~,ks] = max(t(e) - t(s));
            otherwise,      ks = 1:numel(s);              % 'sum' or 'span'
        end
        for q = ks
            seg = s(q):e(q);
            m.E = m.E + trapz(t(seg), abs(V(seg).*Is(seg)));
        end
        if strcmp(spec.arcMode, 'span')
            m.Tarc = t(e(ks(end))) - t(s(ks(1)));
        else
            m.Tarc = sum(t(e(ks)) - t(s(ks)));
        end
    end

    % Battery energy and efficiency (primary current = battery current)
    Ebat = 0;
    if ~isempty(cseg), Ebat = p.Vbat * trapz(t(cseg), I(cseg)); end
    if Ebat > 0, m.eff = m.E / Ebat; end

    % Switch stress: peak voltage and average dissipation
    m.Vsw = p.Vbat + m.Vpk/spec.nTurns;     % estimate
    if ~isempty(cfg.sig.Vsw)
        try
            [~, w] = uniq(out.(cfg.sig.Vsw));
            m.Vsw = max(abs(w));
        catch
        end
    end
    Econd = 0;
    if ~isempty(cseg), Econd = spec.Ron*trapz(t(cseg), I(cseg).^2); end
    Esw = Econd + 0.5*m.Vsw*m.Ipk*spec.tOff;
    m.Psw = Esw * (p.rpm/60) * spec.sparksPerRev;
end

function [t, d] = uniq(ts)
    [t, iu] = unique(ts.Time(:));
    d = ts.Data(:);
    d = d(iu);
end

% ---------------- summaries for multi-run tests ----------------
function [result, detail] = coilSummary(R, T, nom, spec)
    % Group runs by (L, Isat); a coil passes if all voltages pass.
    P  = cellfun(@(r) [r.L r.Isat], T.runs, 'UniformOutput', false);
    P  = vertcat(P{:});
    [U,~,g] = unique(P, 'rows');
    best = Inf; bestU = [NaN NaN]; nomOK = false;
    for u = 1:size(U,1)
        ok = all([R(g==u).ok]);
        rating = 0.5*U(u,1)*max([R(g==u).Ipk])^2;     % 1/2 * L * peak current^2
        if ok && rating < best, best = rating; bestU = U(u,:); end
        if ok && abs(U(u,1)-nom.L) < 1e-9 && U(u,2) == nom.Isat, nomOK = true; end
    end
    result = ternary(nomOK,'PASS','FAIL');
    if isfinite(best)
        detail = sprintf('smallest passing: L=%.2f mH, Isat label %.0f A, rating 1/2*L*Ipk^2 = %.1f mJ (%.0f%% below fixed-dwell %.0f mJ)', ...
            bestU(1)*1e3, bestU(2), best*1e3, 100*(1-best/spec.Ecoil_fixed), spec.Ecoil_fixed*1e3);
    else
        detail = 'no coil in the grid passed';
    end
end

function [result, detail] = threshSummary(R, T)
    th = cellfun(@(r) r.Ithresh, T.runs);
    U = unique(th);
    good = [];
    for u = 1:numel(U)
        if all([R(th==U(u)).ok]), good(end+1) = U(u); end %#ok<AGROW>
    end
    result = 'INFO';
    if isempty(good), detail = 'no threshold passed at 9 and 14.5 V';
    else, detail = sprintf('passing thresholds: %.1f to %.1f A', min(good), max(good)); end
end

function [result, detail] = marginSummary(R, T, spec, eng)
    % Available voltage = worst (lowest) open-circuit peak per rpm.
    % Required voltage  = engine map, every load at that rpm. Margin = available / required.
    rp = cellfun(@(r) r.rpm, T.runs);
    Ur = unique(rp);
    worst = Inf; where = ''; minV = Inf;
    for u = 1:numel(Ur)
        Vav = min([R(rp==Ur(u)).Vpk]);
        minV = min(minV, Vav);
        for ld = eng.load
            Vreq = interp2(eng.rpm, eng.load, eng.Vbd, Ur(u), ld);
            mg = Vav / Vreq;
            if mg < worst, worst = mg; where = sprintf('load %.2f at %d rpm', ld, Ur(u)); end
        end
    end
    result = ternary(worst >= spec.marginMin,'PASS','FAIL');
    detail = sprintf('worst margin %.2f at %s (need >= %.2f); lowest available %.1f kV', ...
                     worst, where, spec.marginMin, minV/1e3);
end

function [result, detail] = gapSummary(R, T, spec)
    g = cellfun(@(r) r.gap, T.runs);
    ok = [R.ok];
    [gs, ix] = sort(g); oks = ok(ix);
    f = find(~oks, 1);
    if isempty(f), mx = gs(end); elseif f == 1, mx = NaN; else, mx = gs(f-1); end
    need = g <= spec.gapMaxOK;
    result = ternary(all(ok(need)),'PASS','FAIL');
    if isnan(mx)
        detail = 'spark fails even at the smallest gap';
    else
        detail = sprintf('spec met up to %.2f mm gap (must reach %.2f mm)', mx, spec.gapMaxOK);
    end
end

function [result, detail] = foulSummary(R, T, spec)
    Rs = cellfun(@(r) r.Rshunt, T.runs);
    ok = [R.ok];
    [rs, ix] = sort(Rs, 'descend'); oks = ok(ix);
    f = find(~oks, 1);
    if isempty(f), mn = rs(end); elseif f == 1, mn = NaN; else, mn = rs(f-1); end
    need = Rs >= spec.RshMinOK;
    result = ternary(all(ok(need)),'PASS','FAIL');
    if isnan(mn)
        detail = 'spark fails even with the cleanest plug';
    else
        detail = sprintf('spec met down to %.0f kohm shunt (must reach %.0f kohm)', mn/1e3, spec.RshMinOK/1e3);
    end
end

function [result, detail] = sizeSummary(R, T, nom, cfg)
    % Stored energy E = 1/2 * L * Ipk^2 of the final design vs the reference coil.
    % Size estimates (assumptions, state them on the slide):
    %   linear  : core + winding volume and mass scale with stored energy        (gapped core, energy held in the gap)
    %   area-prod: volume scales as E^0.75 (area-product rule for a fixed flux density and current density)
    % The true value lies between measured TVS coil data and these bounds, so give the TVS coil's mass/volume to get grams.
    Ipk  = max([R.Ipk]);
    Enew = 0.5*nom.L*Ipk^2;
    ref  = cfg.ref;
    Eref = 0.5*ref.L*ref.Ipk^2;
    dE   = 1 - Enew/Eref;                    % stored-energy reduction
    dLin = 1 - (Enew/Eref);                  % volume/mass reduction if proportional to E
    dAp  = 1 - (Enew/Eref)^0.75;             % volume/mass reduction by the area-product rule
    result = 'INFO';
    detail = sprintf('design %.1f mJ (L %.2f mH, Ipk %.2f A) vs ref "%s" %.1f mJ (L %.2f mH, Ipk %.1f A): energy -%.0f%%, est. size/weight -%.0f%% (area-product rule) to -%.0f%% (proportional to energy)', ...
        Enew*1e3, nom.L*1e3, Ipk, ref.name, Eref*1e3, ref.L*1e3, ref.Ipk, 100*dE, 100*dAp, 100*dLin);
    if isfinite(ref.mass_g)
        detail = [detail sprintf('; mass %.0f g -> %.0f to %.0f g', ref.mass_g, ref.mass_g*(1-dLin), ref.mass_g*(1-dAp))];
    end
    if isfinite(ref.vol_cm3)
        detail = [detail sprintf('; volume %.0f cm3 -> %.0f to %.0f cm3', ref.vol_cm3, ref.vol_cm3*(1-dLin), ref.vol_cm3*(1-dAp))];
    end
    if ~isfinite(ref.mass_g) && ~isfinite(ref.vol_cm3)
        detail = [detail '; give ref.mass_g / ref.vol_cm3 for grams and cm3'];
    end
end

function [result, detail] = demandSummary(R, T, spec, nom)
    ok = all(isfinite([R.Ipk])) && all([R.Tarc] >= spec.Tmin);  parts = {};
    for q = 1:3:numel(R)                                      % one group of three (MAP 30/60/100) per rpm
        Ip = [R(q:q+2).Ipk];  E = [R(q:q+2).E]*1e3;
        ok = ok && Ip(1) <= Ip(2) + 0.05 && Ip(2) <= Ip(3) + 0.05 && Ip(1) <= 0.9*nom.Ithresh;
        parts{end+1} = sprintf('%.0f rpm: Ipk %.2f/%.2f/%.2f A, arc %.0f/%.0f/%.0f mJ', R(q).rpm, Ip, E); %#ok<AGROW>
    end
    result = ternary(ok,'PASS','FAIL');
    detail = ['Ipk at MAP 30/60/100 (must not fall with load, and part load <= 90% of the full-charge target): ' strjoin(parts, ' | ')];
end

function [result, detail] = cmpSummary(R, T)
    ok = true; parts = {};
    for q = 1:2:numel(R)
        on = abs(R(q).errDeg);  off = abs(R(q+1).errDeg);
        ok = ok && isfinite(on) && isfinite(off) && on <= off + 0.1;
        parts{end+1} = sprintf('%.0f V %.0f rpm: |err| table %.2f vs RL %.2f deg', R(q).Vbat, R(q).rpm, on, off); %#ok<AGROW>
    end
    result = ternary(ok,'PASS','FAIL');
    detail = ['last-spark angle error: ' strjoin(parts, ' | ')];
end

function [result, detail] = baseSummary(R, T, spec)
    % Reference fixed-dwell coil: report peak current, stored energy, arc energy, duration, efficiency.
    parts = cell(1, numel(R));
    for k = 1:numel(R)
        Es = 0.5*T.runs{k}.L*R(k).Ipk^2;
        Eb = NaN; if R(k).eff > 0, Eb = R(k).E/R(k).eff; end
        parts{k} = sprintf('%.1f V: Ipk %.1f A, stored %.0f mJ, arc %.0f mJ, %.2f ms, batt %.0f mJ, eff %.0f%%', ...
            R(k).Vbat, R(k).Ipk, Es*1e3, R(k).E*1e3, R(k).Tarc*1e3, Eb*1e3, 100*R(k).eff);
    end
    result = 'INFO';
    detail = strjoin(parts, ' | ');
end

function [result, detail] = effSummary(R, T)
    parts = cell(1, numel(R));
    for k = 1:numel(R)
        parts{k} = sprintf('%.1f V: %.0f%%', T.runs{k}.Vbat, 100*R(k).eff);
    end
    result = 'INFO';
    detail = ['efficiency ' strjoin(parts, ', ')];
end

% ---------------- crank signal tests (standalone) ----------------
function [result, detail] = runCrank(T, spec)
    p = T.runs{1}; nRev = 30; rng(1);
    [t, ang, theta, s] = genCrank(p.rpm0, p.rpm1, nRev, p.fault);
    d = decodeCrank(t);

    rerr = []; aerr = [];
    for q = 1:numel(d.idx)
        k = d.idx(q);
        if ~d.normal(q) || k <= 60 || isnan(ang(k)), continue; end
        rt = p.rpm0 + s*t(k);                          % true rpm at this tooth
        rerr(end+1) = abs(1/d.Tp(q) - rt) / rt;        %#ok<AGROW>
        tf = t(k) + 5*d.Tp(q);                         % fire 30 deg (5 slots) after this tooth
        aerr(end+1) = abs(theta(tf) - (ang(k) + 30));  %#ok<AGROW>
    end

    v = d.valid;
    if strcmp(p.fault,'dropout')
        % must detect the loss (some revs invalid) and recover (last 3 revs valid)
        syncOK = any(~v) && all(v(end-2:end));
    else
        syncOK = all(v);
    end
    ok = syncOK && max(rerr) <= spec.rpmErrMax && max(aerr) <= spec.angErrMax;
    [ok2, txt2] = ctrlDecoder(p, t, s, nRev, spec);      % the same edges through the real decoder in ign_ctrl.m
    ok = ok && ok2;
    result = ternary(ok,'PASS','FAIL');
    detail = sprintf('valid revs %d/%d, rpm err %.2f%%, angle err %.2f deg, glitches rejected %d, missed teeth %d', ...
        sum(v), numel(v), 100*max(rerr), max(aerr), d.glitch, d.missed);
    detail = [detail ' | ign_ctrl: ' txt2];
end

% ---------------- controller unit tests (no Simulink) ----------------
function in = unitIn(in, mn)
    d = struct('Vbat',12, 'rpm',mn, 'MAP',100, 'TPS',50, 'ECT',80, 'IAT',30, 'enable',1, 'knock',NaN, 'cam',NaN);
    f = fieldnames(d);
    for j = 1:numel(f), if ~isfield(in, f{j}), in.(f{j}) = d.(f{j}); end, end
end

function x = at(v, i, t)
    if isa(v,'function_handle'), x = v(t); else, x = v(min(i, numel(v))); end
end

function o = ctrlLoop(r0, r1, nRev, in, hook, plant)
    % Runs ign_ctrl on a generated 60-2 signal at its own task rate. plant = true closes the loop through a mini RL coil
    % (L 3.98 mH, R 0.64 ohm, saturation at 7 A -> 12 % inductance). Records gate, advance, retard, limp, misfires, true crank angle.
    [te, s, theta] = genCrank(r0, r1, nRev, 'none');
    mn = (r0 + r1)/2;  Tn = 1/mn;  Ts = min(20e-6, 0.02*Tn);
    w  = min(0.5*Tn, 0.8*[diff(te) Inf]);  w = max(w, 1.5*Ts);
    tt = [0 reshape([te; te + w], 1, [])];  vv = [0 repmat([1 0], 1, numel(te))];
    [tt, iu] = unique(tt);  vv = vv(iu);
    tg = 0:Ts:(te(end) + 0.01);  tr = interp1(tt, vv, tg, 'previous', 0);
    in = unitIn(in, mn);
    h = struct('dbgSync',true, 'Ts',Ts, 'scanHW',false, 'useAngleSched',true, 'useEngineMaps',true, 'trigOffsetDeg',0, 'missHold',1e3);   % no coil here: misfire counting off unless a test asks for it
    f = fieldnames(hook);  for j = 1:numel(f), h.(f{j}) = hook.(f{j}); end
    setappdata(0, 'ign_test', h);
    cl = onCleanup(@() rmappdata(0,'ign_test')); %#ok<NASGU>
    n = numel(tg);  o = struct('t',tg, 'gate',zeros(1,n), 'adv',nan(1,n), 'kr',nan(1,n), 'limp',false(1,n), 'mc',nan(1,n), ...
        'theta',theta, 'starts',[], 'sparkT',[], 'advStart',[]);
    L = 3.98e-3;  R = 0.64;  I = 0;  gPrev = 0;
    for i = 1:n
        t = tg(i);  Vb = at(in.Vbat, i, t);
        Is = 0; if plant, Is = I; end
        g = ign_ctrl(t, Is, Vb, at(in.rpm,i,t), at(in.MAP,i,t), tr(i), at(in.cam,i,t), at(in.knock,i,t), ...
                     at(in.TPS,i,t), at(in.ECT,i,t), at(in.IAT,i,t), at(in.enable,i,t));
        d = getappdata(0,'ign_sync');
        o.gate(i) = g;  o.adv(i) = d.adv;  o.kr(i) = d.knockRet;  o.limp(i) = d.limp;  o.mc(i) = d.missCnt;
        if g > 0.5 && gPrev < 0.5, o.starts(end+1) = t;  o.advStart(end+1) = d.adv; end %#ok<AGROW>
        if g < 0.5 && gPrev > 0.5 && plant, o.sparkT(end+1) = t; end %#ok<AGROW>
        gPrev = g;
        if plant
            if g > 0.5
                Lc = L;  if I > 7, Lc = 0.12*L; end
                I = I + Ts*(Vb - R*I)/Lc;
            else
                I = 0;                                   % coil discharges into the spark
            end
        end
    end
end

function m = medAdv(o)
    m = median(o.adv(o.t > 0.5*o.t(end)));
end

function e = sparkErr(o, nSkip)
    % true crank-angle error of each spark vs the scheduled angle (360 - advance at charge start); + = late
    k = (nSkip+1):min(numel(o.sparkT), numel(o.advStart));
    phi = mod(o.theta(o.sparkT(k)), 360);
    e = mod(phi - (360 - o.advStart(k)) + 180, 360) - 180;
end

function [result, detail] = runUnit(T, spec)
    okAll = true;  parts = {};
    for q = 1:numel(T.runs)
        [ok, d] = runUnit1(T.runs{q}, spec);
        okAll = okAll && ok;  parts{end+1} = d; %#ok<AGROW>
    end
    result = ternary(okAll,'PASS','FAIL');
    detail = strjoin(parts, ' || ');
end

function [ok, detail] = runUnit1(p, spec)
    ok = false;  detail = '';
    switch p.kind
        case 'map'
            rp = [1500 3000 6000 9000];  mp = [40 100];  a = nan(numel(rp),2);
            for i = 1:numel(rp), for j = 1:2
                a(i,j) = medAdv(ctrlLoop(rp(i), rp(i), 15, struct('MAP',mp(j)), struct(), false));
            end, end
            ok = all(a(:) >= 5 & a(:) <= 45) && all(a(:,1) >= a(:,2));
            detail = ['adv MAP 40/100 at 1500/3000/6000/9000 rpm: ' sprintf('%.1f/%.1f  ', a.')];
        case 'temp'
            ok = true;  detail = '';
            for rp = [3000 6000]
                a = [medAdv(ctrlLoop(rp,rp,15,struct('MAP',60,'ECT',-20),struct(),false)), ...
                     medAdv(ctrlLoop(rp,rp,15,struct('MAP',60,'ECT',80), struct(),false)), ...
                     medAdv(ctrlLoop(rp,rp,15,struct('MAP',60,'ECT',120),struct(),false)), ...
                     medAdv(ctrlLoop(rp,rp,15,struct('MAP',60,'IAT',60), struct(),false))];
                ok = ok && a(1) > a(2) && a(2) > a(3) && a(4) < a(2);
                detail = [detail sprintf('%d rpm: adv ECT -20/80/120 = %.1f/%.1f/%.1f, IAT 60 = %.1f deg; ', rp, a)];
            end
        case 'idle'
            rp = [1100 1450 1800];  ok = true;  detail = '';
            for mp = [35 50]
                dlt = nan(1,3);
                for i = 1:3
                    a1 = medAdv(ctrlLoop(rp(i), rp(i), 15, struct('MAP',mp,'TPS',1),  struct(), false));
                    a0 = medAdv(ctrlLoop(rp(i), rp(i), 15, struct('MAP',mp,'TPS',50), struct(), false));
                    dlt(i) = a1 - a0;
                end
                ok = ok && dlt(1) > 0.2 && dlt(3) < -0.2 && all(abs(dlt) <= 5.01);
                detail = [detail sprintf('MAP %d: idle correction at 1100/1450/1800 rpm = %+.2f/%+.2f/%+.2f deg; ', mp, dlt)];
            end
        case 'crank'
            a = [medAdv(ctrlLoop(250, 250, 12, struct('TPS',0), struct('crankAdv',7), false)), medAdv(ctrlLoop(350, 350, 12, struct('TPS',0), struct('crankAdv',7), false))];
            b = [medAdv(ctrlLoop(3000, 3000, 15, struct('TPS',20), struct('crankAdv',7), false)), medAdv(ctrlLoop(6000, 6000, 15, struct('TPS',60), struct('crankAdv',7), false))];
            ok = all(abs(a - 7) < 0.1) && all(abs(b - 7) > 0.5);
            detail = sprintf('adv at 250/350 rpm = %.1f/%.1f deg (hook 7), at 3000/6000 rpm = %.1f/%.1f deg', a, b);
        case 'knock'
            nR = 80;  tRev = 60/3000;
            o = ctrlLoop(3000, 3000, nR, struct('MAP',100, 'knock',@(t) double(t < 20*tRev)), ...
                         struct('knockStep',2, 'knockMax',6, 'knockRec',0.25), false);
            pk = max(o.kr);  ok = abs(pk - 6) < 1e-6 && o.kr(end) < pk && o.kr(end) >= 0;
            detail = sprintf('retard peak %.1f deg (limit 6), end %.2f deg after quiet revolutions', pk, o.kr(end));
            o2 = ctrlLoop(3000, 3000, 60, struct('MAP',100, 'knock',@(t) double(t < 30*tRev)), struct('knockStep',2, 'knockMax',10, 'knockRec',0.25), false);
            pk2 = max(o2.kr);  ok = ok && abs(pk2 - 10) < 1e-6 && o2.kr(end) < pk2;
            detail = [detail sprintf('; 2nd run peak %.1f deg (limit 10), end %.2f deg', pk2, o2.kr(end))];
        case 'limp'
            ok = true;  detail = '';
            for rp = [3000 6000]
                o = ctrlLoop(rp, rp, 40, struct(), struct('limpAdv',8,'missHold',0.05), false);     % no current ever flows: every charge ends in a fault
                ok = ok && o.limp(end) && o.adv(end) <= 8.01;
                detail = [detail sprintf('%d rpm: limp %d, misfires %d, advance %.1f deg (cap 8); ', rp, o.limp(end), o.mc(end), o.adv(end))];
            end
        case 'cut'
            g1 = sum(ctrlLoop(3000, 3000, 12, struct('enable',1), struct(), false).gate);
            g0 = sum(ctrlLoop(3000, 3000, 12, struct('enable',0), struct(), false).gate);
            h1 = sum(ctrlLoop(10000,10000, 20, struct(), struct(), false).gate);
            h0 = sum(ctrlLoop(11500,11500, 20, struct(), struct(), false).gate);
            k1 = sum(ctrlLoop(6000, 6000, 20, struct('enable',1), struct(), false).gate);
            k0 = sum(ctrlLoop(6000, 6000, 20, struct('enable',0), struct(), false).gate);
            m1 = sum(ctrlLoop(10500,10500, 20, struct(), struct(), false).gate);
            m0 = sum(ctrlLoop(13000,13000, 20, struct(), struct(), false).gate);
            ok = g1 > 0 && g0 == 0 && h1 > 0 && h0 == 0 && k1 > 0 && k0 == 0 && m1 > 0 && m0 == 0;
            detail = sprintf('gate-on samples: enable 1/0 = %d/%d (3000 rpm), %d/%d (6000 rpm); 10000/11500 rpm = %d/%d, 10500/13000 rpm = %d/%d', g1, g0, k1, k0, h1, h0, m1, m0);
        case 'uvlo'
            g5  = sum(ctrlLoop(3000, 3000, 12, struct('Vbat',5),  struct(), false).gate);
            g12 = sum(ctrlLoop(3000, 3000, 12, struct('Vbat',12), struct(), false).gate);
            h5  = sum(ctrlLoop(6000, 6000, 20, struct('Vbat',5),  struct(), false).gate);
            h12 = sum(ctrlLoop(6000, 6000, 20, struct('Vbat',12), struct(), false).gate);
            ok = g5 == 0 && g12 > 0 && h5 == 0 && h12 > 0;
            detail = sprintf('gate-on samples: 5/12 V = %d/%d (3000 rpm), %d/%d (6000 rpm)', g5, g12, h5, h12);
        case 'cam'
            rpm = 3000;
            n0 = numel(ctrlLoop(rpm, rpm, 40, struct(), struct(), false).starts);
            n1 = numel(ctrlLoop(rpm, rpm, 40, struct('cam',@(t) double(mod(floor(t*rpm/60),2) == 0)), struct(), false).starts);
            rp2 = 6000;
            m0 = numel(ctrlLoop(rp2, rp2, 40, struct(), struct(), false).starts);
            m1 = numel(ctrlLoop(rp2, rp2, 40, struct('cam',@(t) double(mod(floor(t*rp2/60),2) == 0)), struct(), false).starts);
            ok = n0 > 0 && n1/n0 > 0.4 && n1/n0 < 0.6 && m0 > 0 && m1/m0 > 0.4 && m1/m0 < 0.6;
            detail = sprintf('charge starts no cam/with cam: %d/%d (3000 rpm), %d/%d (6000 rpm), expect ratio about 0.5', n0, n1, m0, m1);
        case 'angle'
            o = ctrlLoop(p.r0, p.r1, p.nRev, struct('Vbat',p.Vbat), struct(), true);
            e = sparkErr(o, 4);
            nExp = p.nRev - 5;
            ok = numel(e) >= 0.8*nExp && sqrt(mean(e.^2)) <= 1.5 && max(abs(e)) <= 4;
            detail = sprintf('%d sparks (expect about %d), angle error rms %.2f / max %.2f deg (limits 1.5 / 4)', numel(e), nExp, sqrt(mean(e.^2)), max(abs(e)));
        case 'dwellcmp'
            oOn  = ctrlLoop(p.r0, p.r1, p.nRev, struct('Vbat',p.Vbat), struct('useDwellTable',true),  true);
            oOff = ctrlLoop(p.r0, p.r1, p.nRev, struct('Vbat',p.Vbat), struct('useDwellTable',false), true);
            eOn = sparkErr(oOn, 10);  eOff = sparkErr(oOff, 10);
            rOn = sqrt(mean(eOn.^2));  rOff = sqrt(mean(eOff.^2));
            ok = ~isempty(eOn) && ~isempty(eOff) && rOn <= rOff + 0.1;
            detail = sprintf('angle error rms: table + learning %.2f deg, RL formula %.2f deg', rOn, rOff);
    end
end

function [ok, txt] = ctrlDecoder(p, te, s, nRev, spec)
    % Feed the tooth edges to ign_ctrl (angle mode) and check its speed estimate and sync state.
    mn  = (p.rpm0 + p.rpm1)/2;  Tn = 1/mn;
    Ts  = min(20e-6, 0.02*Tn);
    w   = min(0.5*Tn, 0.8*[diff(te) Inf]);  w = max(w, 1.5*Ts);
    tt  = [0 reshape([te; te + w], 1, [])];  vv = [0 repmat([1 0], 1, numel(te))];
    [tt, iu] = unique(tt);  vv = vv(iu);
    tg  = 0:Ts:(te(end) + 0.02);
    tr  = interp1(tt, vv, tg, 'previous', 0);
    setappdata(0, 'ign_test', struct('dbgSync',true, 'Ts',Ts, 'scanHW',false, 'useAngleSched',true, 'useEngineMaps',false));
    cl  = onCleanup(@() rmappdata(0,'ign_test')); %#ok<NASGU>
    wE  = nan(size(tg));  sy = false(size(tg));
    for i = 1:numel(tg)
        ign_ctrl(tg(i), 0, 12, p.rpm0, NaN, tr(i));
        d = getappdata(0,'ign_sync');
        if isstruct(d), wE(i) = d.wEst/6; sy(i) = d.syncOK; end
    end
    rt   = p.rpm0 + s*tg;                                   % true rpm
    t0   = 3*60/mn;                                         % ignore the first 3 revolutions (sync-up)
    if strcmp(p.fault,'dropout'), t0 = max(t0, te(end) - 10*60/mn); end
    use  = tg > t0 & isfinite(wE);
    err  = max(abs(wE(use) - rt(use))./rt(use));
    ok   = any(use) && sy(end) && err <= spec.rpmErrMax;
    txt  = sprintf('rpm err %.2f%%, sync at end %d', 100*err, sy(end));
end

function [t, ang, theta, s] = genCrank(rpm0, rpm1, nRev, fault)
    % 60-2 wheel: 60 slots per rev, slots 59 and 60 missing. rpm ramps linearly.
    mn = (rpm0 + rpm1)/2;
    s  = (rpm1 - rpm0) / (nRev*60/mn);            % rpm per second
    k  = 1:nRev*60;
    k  = k(~ismember(mod(k,60), [58 59]));
    ang = 6*k;                                    % tooth angle (deg)
    if s ~= 0
        t = (-rpm0 + sqrt(rpm0^2 + 2*s*ang/6)) / s;
    else
        t = ang / (6*rpm0);
    end
    Tp = 1/mn;                                    % nominal tooth period (s)
    switch fault
        case 'jitter'
            t = t + 0.01*Tp*randn(size(t));
        case 'missing'
            idx = 30:290:numel(t); t(idx) = []; ang(idx) = [];
        case 'dropout'
            idx = 200:204; t(idx) = []; ang(idx) = [];
        case 'noise'
            sel = rand(size(t)) < 0.10;
            tg = t(sel) + 0.1*Tp; ag = nan(size(tg));
            t = [t tg]; ang = [ang ag];
            [t, o] = sort(t); ang = ang(o);
    end
    theta = @(tt) 6*(rpm0*tt + 0.5*s*tt.^2);      % true crank angle (deg) at time tt
end

function d = decodeCrank(edges)
    % Edge-time decoder: rejects glitches, tolerates one missing tooth by slot counting,
    % finds the gap, and flags a revolution invalid if it does not contain 57 tooth intervals.
    Tp = median(diff(edges(1:9)));
    acc = 1; slots = 0; dirty = false; started = false;
    d = struct('valid',[],'idx',[],'Tp',[],'normal',[],'glitch',0,'missed',0);
    for k = 2:numel(edges)
        dtk = edges(k) - edges(acc);
        r = dtk / Tp;
        if r < 0.5                          % too soon after last edge: noise, reject
            d.glitch = d.glitch + 1;
            continue
        end
        acc = k;
        isNormal = false;
        if r < 1.5                          % normal tooth
            Tp = 0.8*Tp + 0.2*dtk; slots = slots + 1; isNormal = true;
        elseif r < 2.5                      % one tooth missing
            Tp = 0.8*Tp + 0.2*dtk/2; slots = slots + 2; d.missed = d.missed + 1;
        elseif r < 3.5                      % the 60-2 gap: one revolution complete
            if started
                d.valid(end+1) = (~dirty) && (slots == 57); %#ok<AGROW>
            end
            started = true; slots = 0; dirty = false;
        else                                % too long without an edge: sync lost
            dirty = true;
        end
        d.idx(end+1) = k; d.Tp(end+1) = Tp; d.normal(end+1) = isNormal; %#ok<AGROW>
    end
    d.valid = logical(d.valid);
end

% ---------------- tests 64-71: ML sensor monitor, learned knock map, tip-in, ECT x load trim, persistence (no Simulink) ----------------
function [result, detail] = runMl(T)
    try
        switch T.runs{1}.kind
            case 't64', [result, detail] = mlT64();
            case 't65', [result, detail] = mlT65();
            case 't66', [result, detail] = mlT66();
            case 't67', [result, detail] = mlT67();
            case 't68', [result, detail] = mlT68();
            case 't69', [result, detail] = mlT69();
            case 't70', [result, detail] = mlT70();
            case 't71', [result, detail] = mlT71();
            otherwise,  [result, detail] = runGap(T);
        end
    catch ME
        result = 'FAIL';  detail = ['error: ' ME.message];
    end
end

function D = mlDefaults()
    D = struct('mlBand', 8, 'mlZ', 5, 'mlHold', 10, 'mlJump', 0.10);      % the shipped defaults, independent of any ml_cal_override
end

function ok = mlHavePrior()
    ok = true;
    try, evalin('base','pl_rpm;'); evalin('base','pl_throttle;'); evalin('base','pl_MAP_ratio;'); catch, ok = false; end
end

function [res, det] = mlT64()
    if ~mlHavePrior(), res = 'SKIP'; det = 'needs pl_rpm / pl_throttle / pl_MAP_ratio from Engine_model.m'; return; end
    [t, rpm0, tps0, map0] = mlSynth(0.02);  n = numel(t);  fa = 0;  pe = 0;
    for sd = 1:10
        rng(sd);
        R = ign_ctrl('mlreplay', struct('t',t, 'rpm',rpm0, 'tps',tps0 + 0.2*randn(n,1), 'map',map0 + 0.3*randn(n,1), 'cal',mlDefaults()));
        fa = fa + any(R.flag | R.noisy);  pe = max(pe, R.priorErrMax);
    end
    res = ternary(fa == 0, 'PASS', 'FAIL');
    det = sprintf('false alarms %d/10 runs, largest steady-state error vs engine map %.1f kPa (band 8)', fa, pe);
end

function [res, det] = mlT65()
    if ~mlHavePrior(), res = 'SKIP'; det = 'needs pl_* from Engine_model.m'; return; end
    L = {'MAP offset +20','mapoff',20,true; 'MAP offset +10','mapoff',10,false; 'MAP offset -10','mapoff',-10,false; ...
         'MAP gain -20%','mapgain',-0.2,false; 'MAP noise 3 kPa','mapnoise',3,false; 'MAP noise 6 kPa','mapnoise',6,true; 'MAP stuck','mapstuck',0,true};
    ok = true;  parts = cell(1, size(L,1));
    for q = 1:size(L,1)
        [d, lat, a] = mlEvalFault(L{q,2}, L{q,3}, 5);
        good = d >= 0.8 && lat <= 6 && (~L{q,4} || a >= 0.8);
        ok = ok && good;
        parts{q} = sprintf('%s: det %.0f%%, lat %.1f s, MAP blamed %.0f%%%s', L{q,1}, 100*d, lat, 100*a, ternary(good,'',' [FAIL]'));
    end
    res = ternary(ok,'PASS','FAIL');  det = strjoin(parts, ' | ');
end

function [res, det] = mlT66()
    if ~mlHavePrior(), res = 'SKIP'; det = 'needs pl_* from Engine_model.m'; return; end
    L = {'TPS offset +20','tpsoff',20,true; 'TPS offset +10','tpsoff',10,false; 'TPS offset -15','tpsoff',-15,false; 'TPS stuck','tpsstuck',0,false};
    ok = true;  parts = cell(1, size(L,1));
    for q = 1:size(L,1)
        [d, lat, a] = mlEvalFault(L{q,2}, L{q,3}, 5);
        good = d >= 0.8 && lat <= 6 && (~L{q,4} || a >= 0.7);
        ok = ok && good;
        parts{q} = sprintf('%s: det %.0f%%, lat %.1f s, TPS blamed %.0f%%%s', L{q,1}, 100*d, lat, 100*a, ternary(good,'',' [FAIL]'));
    end
    res = ternary(ok,'PASS','FAIL');  det = strjoin(parts, ' | ');
end

function [det, lat, att] = mlEvalFault(kind, sz, nSeeds)
    [t, rpm0, tps0, map0] = mlSynth(0.02);  n = numel(t);  k0 = round(0.5*n);
    dets = false(nSeeds,1);  lats = nan(nSeeds,1);  atts = nan(nSeeds,1);
    for sd = 1:nSeeds
        rng(100*sd + 7);
        map = map0 + 0.3*randn(n,1);  tps = tps0 + 0.2*randn(n,1);
        [map, tps] = mlApplyFault(kind, sz, k0, map, tps);
        R = ign_ctrl('mlreplay', struct('t',t, 'rpm',rpm0, 'tps',tps, 'map',map, 'cal',mlDefaults()));
        on = R.flag | R.noisy;  on(1:k0-1) = false;
        if any(on)
            dets(sd) = true;  k1 = find(on, 1);  lats(sd) = t(k1) - t(k0);
            if strncmp(kind, 'map', 3), atts(sd) = double(R.who(k1) == 1 || R.noisy(k1)); else, atts(sd) = double(R.who(k1) == 2); end
        end
    end
    det = mean(dets);  lat = median(lats, 'omitnan');  att = mean(atts, 'omitnan');
    if isnan(lat), lat = Inf; end
    if isnan(att), att = 0; end
end

function [res, det] = mlT67()
    if ~mlHavePrior(), res = 'SKIP'; det = 'needs pl_* from Engine_model.m'; return; end
    f = mlPriorMapFn();
    tpsF = @(t) 20 + 40*(mod(floor(t/1.5), 2) == 1);                   % 20 % / 60 % every 1.5 s, constant 3000 rpm
    mapH = @(t) f(3000, tpsF(t)) + 0.3*sin(2e4*t);
    mapF = @(t) mapH(t) + 20*(t >= 5);                                  % +20 kPa MAP offset from 5 s
    Ts = 100e-6;  stop = 9;
    oH = mlLoopSlow(3000, stop, Ts, struct('map',mapH, 'tps',tpsF), struct('mlAct',false));
    oF = mlLoopSlow(3000, stop, Ts, struct('map',mapF, 'tps',tpsF), struct('mlAct',false));
    oO = mlLoopSlow(3000, stop, Ts, struct('map',mapF, 'tps',tpsF), struct('mlAct',true));
    m = oH.t > 6 & mod(oH.t, 1.5) > 0.8;                                % after the fault, settled (outside tip-in)
    aH = median(oH.adv(m));  aF = median(oF.adv(m));  aO = median(oO.adv(m));
    dF = abs(aF - aH);  dO = abs(aO - aH);
    if dF < 0.3
        res = 'SKIP';  det = sprintf('a +20 kPa MAP error moves the advance only %.2f deg here, test not meaningful', dF);
    else
        res = ternary(dO <= 0.3*dF, 'PASS', 'FAIL');
        det = sprintf('advance error: fault, monitor advisory %.2f deg; fault, mlAct %.2f deg (must be <= 30%% of that)', dF, dO);
    end
end

function [res, det] = mlT68()
    tRev = 60/3000;  kn = @(t) double(t < 20*tRev);                     % knock for the first 20 revolutions
    hk = struct('knockStep',2, 'knockMax',6, 'knockRec',0.25);
    hkOff = hk;  hkOff.useAdvTables = false;
    Ts = 100e-6;  inp = struct('map',100, 'tps',50, 'knock',kn);
    oA = mlLoopSlow(3000, 2.0, Ts, inp, hk);      aA = median(oA.adv(oA.t > 1.8));
    oB = mlLoopSlow(3000, 2.0, Ts, inp, hkOff);   aB = median(oB.adv(oB.t > 1.8));
    oC = mlLoopSlow(3000, 8.0, Ts, inp, hk);      aC = median(oC.adv(oC.t > 7.8));
    ok = (aB - aA) >= 2 && aC >= aB - 0.1 && aC > aA + 1;
    res = ternary(ok,'PASS','FAIL');
    det = sprintf('advance 1.8-2 s: learned map on %.2f deg, off %.2f deg (retard %.2f deg, need >= 2); after 8 s %.2f deg (must recover to about %.2f)', aA, aB, aB - aA, aC, aB);
end

function [res, det] = mlT69()
    Ts = 100e-6;  inp = struct('map',60, 'tps',@(t) 10 + 50*(t >= 0.5));
    oN = mlLoopSlow(3000, 1.5, Ts, inp, struct());
    oF = mlLoopSlow(3000, 1.5, Ts, inp, struct('useAdvTables', false));
    b = median(oN.adv(oN.t > 0.3 & oN.t < 0.49));
    lo = min(oN.adv(oN.t > 0.5 & oN.t < 0.8));
    e = median(oN.adv(oN.t > 1.3));
    bF = median(oF.adv(oF.t > 0.3 & oF.t < 0.49));  loF = min(oF.adv(oF.t > 0.5 & oF.t < 0.8));
    net = (b - lo) - (bF - loF);                                          % retard caused by the tip-in logic, ripple removed
    ok = net >= 2 && abs(e - b) <= 0.3;
    res = ternary(ok,'PASS','FAIL');
    det = sprintf('advance before %.2f, lowest after the step %.2f (drop %.2f deg; %.2f deg with the tables off, net tip-in retard %.2f deg, need >= 2), at 1.3-1.5 s %.2f', b, lo, b - lo, bF - loF, net, e);
end

function [res, det] = mlT70()
    Ts = 100e-6;  a = zeros(2,2);  ects = [-20 80];  maps = [40 100];
    for i = 1:2
        for j = 1:2
            o = mlLoopSlow(3000, 0.4, Ts, struct('map',maps(j), 'tps',50, 'ect',ects(i)), struct());
            a(i,j) = median(o.adv(o.t > 0.2));
        end
    end
    d40 = a(1,1) - a(2,1);  d100 = a(1,2) - a(2,2);  ratio = d40/d100;
    ok = d100 > 0.3 && d40 > 0 && ratio > 0.52 && ratio < 0.73;         % table: 50 % at 20 kPa, 75 % at 60 kPa -> 62.5 % at 40 kPa
    res = ternary(ok,'PASS','FAIL');
    det = sprintf('cold (-20 C) extra advance: %.2f deg at 100 kPa, %.2f deg at 40 kPa, ratio %.2f (expect about 0.62)', d100, d40, ratio);
end

function [res, det] = mlT71()
    ign_ctrl('clearknock', 0);
    cl = onCleanup(@() ign_ctrl('clearknock', 0)); %#ok<NASGU>
    tRev = 60/3000;  kn = @(t) double(t < 20*tRev);
    hk = struct('knockStep',2, 'knockMax',6, 'knockRec',0.25, 'knockPersist', true);
    Ts = 100e-6;  inp = struct('map',100, 'tps',50);
    mlLoopSlow(3000, 3.0, Ts, struct('map',100, 'tps',50, 'knock',kn), hk);     % learns, saves at 2 s
    haveFile = isfile('ign_knock_map.mat');
    aL = median(mlSlowAdv(3000, 0.4, Ts, inp, hk));                              % new run: reloads the learned map
    aN = median(mlSlowAdv(3000, 0.4, Ts, inp, struct('knockPersist', false)));   % persistence off
    hS = hk;  hS.knockSig = 1e9;                                                 % signature of another spark map
    aS = median(mlSlowAdv(3000, 0.4, Ts, inp, hS));
    ok = haveFile && (aN - aL) >= 1 && abs(aS - aN) <= 0.1;
    res = ternary(ok,'PASS','FAIL');
    det = sprintf('file written %d; advance with reloaded map %.2f vs %.2f deg without (retard %.2f deg, need >= 1); with a changed signature %.2f (must equal %.2f)', haveFile, aL, aN, aN - aL, aS, aN);
end

function a = mlSlowAdv(rpm, stop, Ts, inp, hk)
    o = mlLoopSlow(rpm, stop, Ts, inp, hk);
    a = o.adv(o.t > 0.5*stop);
end

function o = mlLoopSlow(rpm, stop, Ts, inp, hook)
    % ign_ctrl on a generated constant-speed 60-2 signal at its own task period Ts (no coil). inp fields (scalar or f(t)):
    % map, tps, knock, ect, vbat. Records the advance after all corrections.
    Tp = 1/rpm;  k = 1:ceil(stop/Tp);  k = k(~ismember(mod(k,60), [58 59]));
    te = k*Tp;  te = te(te < stop - Tp);  w = max(0.5*Tp, 1.5*Ts);
    tt = [0 reshape([te; te + w], 1, [])];  vv = [0 repmat([1 0], 1, numel(te))];
    [tt, iu] = unique(tt);  vv = vv(iu);
    tg = 0:Ts:stop;  tr = interp1(tt, vv, tg, 'previous', 0);
    d0 = struct('map',100, 'tps',50, 'knock',NaN, 'ect',80, 'vbat',12);
    f = fieldnames(d0);  for j = 1:numel(f), if ~isfield(inp, f{j}), inp.(f{j}) = d0.(f{j}); end, end
    h = struct('dbgSync',true, 'Ts',Ts, 'scanHW',false, 'useAngleSched',true, 'useEngineMaps',true, 'trigOffsetDeg',0, 'missHold',1e3, ...
               'mlPersist', false, 'knockPersist', false);
    g = fieldnames(hook);  for j = 1:numel(g), h.(g{j}) = hook.(g{j}); end
    setappdata(0, 'ign_test', h);
    cl = onCleanup(@() rmappdata(0, 'ign_test')); %#ok<NASGU>
    n = numel(tg);  o = struct('t', tg, 'adv', nan(1,n));
    for i = 1:n
        t = tg(i);
        ign_ctrl(t, 0, mlAt(inp.vbat,t), rpm, mlAt(inp.map,t), tr(i), NaN, mlAt(inp.knock,t), mlAt(inp.tps,t), mlAt(inp.ect,t), 30, 1);
        d = getappdata(0, 'ign_sync');
        o.adv(i) = d.adv;
    end
end

function x = mlAt(v, t)
    if isa(v, 'function_handle'), x = v(t); else, x = v; end
end

function f = mlPriorMapFn()
    [r, thP, Mm] = mlPriorGrid();
    f = @(rpm, tps) interp2(r', thP(:), Mm, min(max(rpm, r(1)), r(end)), min(max(tps, thP(1)), thP(end)));
end

function [r, thP, Mm] = mlPriorGrid()
    a = double(evalin('base','pl_rpm'));  b = double(evalin('base','pl_throttle'));  c = double(evalin('base','pl_MAP_ratio'));
    a = a(:);  b = b(:);  c = c(:);
    r = unique(a);  th = unique(b);
    if max(th) <= 1.5, thP = th*100; else, thP = th; end
    Mm = nan(numel(th), numel(r));
    [~, ir] = ismember(a, r);  [~, it] = ismember(b, th);
    Mm(sub2ind(size(Mm), it, ir)) = c*101.3;
end

function [t, rpm, tps, map] = mlSynth(Ts)
    % 45 s profile: six operating points of the engine's steady-state map, shuffled and revisited three times, 0.4 s ramps,
    % 150 ms manifold lag, per-cycle zero-order hold (same construction as ml_evaluate 'synthetic').
    [r, thP, Mm] = mlPriorGrid();
    rq = r(round(linspace(2, numel(r) - 1, 6)));  tq = thP(round(linspace(2, numel(thP), 6)));
    rng(7);  seq = [];  for k = 1:3, seq = [seq randperm(6)]; end %#ok<AGROW>
    segT = 2.5;  rampT = 0.4;
    t = (0:Ts:numel(seq)*segT)';  n = numel(t);
    rpmT = zeros(n,1);  tpsT = zeros(n,1);
    for k = 1:n
        s = min(floor(t(k)/segT) + 1, numel(seq));  tin = t(k) - (s-1)*segT;
        cur = [rq(seq(s)) tq(seq(s))];
        if s > 1, prv = [rq(seq(s-1)) tq(seq(s-1))]; else, prv = cur; end
        fr = min(tin/rampT, 1);
        rpmT(k) = prv(1) + fr*(cur(1) - prv(1));  tpsT(k) = prv(2) + fr*(cur(2) - prv(2));
    end
    mT = interp2(r', thP(:), Mm, min(max(rpmT, r(1)), r(end)), min(max(tpsT, thP(1)), thP(end)));
    map = zeros(n,1);  m = mT(1);  held = m;
    for k = 1:n
        m = m + (mT(k) - m)*Ts/0.15;
        if mod(k,2) == 1, held = m; end
        map(k) = held;
    end
    rpm = rpmT;  tps = tpsT;
end

function [map, tps] = mlApplyFault(kind, sz, k0, map, tps)
    idx = (k0:numel(map))';
    switch kind
        case 'mapoff',   map(idx) = map(idx) + sz;
        case 'mapgain',  map(idx) = map(idx)*(1 + sz);
        case 'mapstuck', map(idx) = map(k0);
        case 'mapnoise', map(idx) = map(idx) + sz*randn(numel(idx), 1);
        case 'tpsoff',   tps(idx) = tps(idx) + sz;
        case 'tpsstuck', tps(idx) = tps(k0);
    end
end

%% ===================== NOTES =====================
% Setup order: your Engine_model script (creates Vbd and the pl_* steady-state map) -> add_logging -> your setup paste -> run_all_tests
% 1) Simulink coil block must match cfg.coil: L = 3.8e-3, L_sat = 3.93e-4, magnetic_flux_sat = 2.66e-2.
%    Save the model, because the controller's Ltot is scanned from the saved file.
% 2) Use the final ign_ctrl.m (sensor plausibility check). Preflight warns if it is missing.
% 3) Test 12 diagnosis: in test_all_runs.csv, filter ID = 12 and plot Tspark_ms vs L_H and vs Rarc_ohm.
% 4) Values typed into blocks (cfg.blk, cfg.coil) are changed per run with setBlockParameter and
%    only by tests that set them. The model file itself is never modified by this script.
% 5) Breakdown voltage follows the engine map when rpm changes. Replace the table in section 1 with
%    your corrected Engine_model output.
% 6) Tests 27-33 and 51-89 do not touch Simulink. Tests 83-87 need pl_* too (SKIP without them). Test 75 is a probe: a FAIL means cam-stuck-low silences the ignition. Tests 64-67 need pl_rpm / pl_throttle / pl_MAP_ratio (SKIP without them).
% 7) Do NOT set ign_engine_cam_knock = true in the base workspace when running this suite (it feeds the engine's cam
%    signal to the wrapper and halves the sparks); keep ign_knock_persist = false (test 71 switches persistence on itself).
% 8) Test 71 writes and deletes ign_knock_map.mat in the current folder.

% ---------------- tests 72-87: gap tests (ign_wrap, sensor/cam/knock/Vbat faults, ML held-out) - no Simulink ----------------
function [result, detail] = runGap(T)
    n = sscanf(T.runs{1}.kind, 'g%d');
    try
        gCleanAll();
        [ok, detail] = feval(sprintf('gapT%d', n));
        gCleanAll();
        if any(n == 4:7), detail = ['[controller-level: model has no cam/knock input] ' detail]; end
        if ~isempty(strfind(detail, 'SKIPPED')), result = 'SKIP'; else, result = ternary(ok, 'PASS', 'FAIL'); end
    catch ME
        gCleanAll();  result = 'FAIL';  detail = ['error: ' ME.message];
    end
end

function tf = gHasPl()
tf = evalin('base', 'exist(''pl_rpm'',''var'') && exist(''pl_throttle'',''var'') && exist(''pl_MAP_ratio'',''var'')');
end

function [ok, d] = gapT1()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    t = (0:1e-5:0.1)';  n = numel(t);
    in = [t, zeros(n,1), 12*ones(n,1), 3000*ones(n,1), 60*ones(n,1), nan(n,1), nan(n,1), nan(n,1), 20*ones(n,1), 40*ones(n,1), 30*ones(n,1), ones(n,1)];
    hook = struct('Ts', 1e-5, 'scanHW', false);
    gDir = gRunDirect(in, hook);
    gW12 = gRunWrap(in, hook);
    in10 = in(:, [1:6 9 10 11 12]);                                   % legacy order: t Ipri Vbat rpm MAP trig TPS ECT IAT enable
    gW10 = gRunWrap(in10, hook);
    inSw = in;  inSw(:, [9 10]) = in(:, [10 9]);                      % negative control: TPS and ECT swapped must change the output
    gSw  = gRunWrap(inSw, hook);
    a = isequal(gDir, gW12);  b = isequal(gDir, gW10);  c = ~isequal(gDir, gSw);
    ok = a && b && c;
    d = sprintf('12-in match %d, 10-in match %d, swap detected %d (%d gate edges)', a, b, c, sum(abs(diff(gDir))));
    if sum(abs(diff(gDir))) == 0, ok = false; d = [d ' - no gate activity, test has no power']; end
end

function [ok, d] = gapT2()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    o1 = gLoop(struct('r0',4000,'r1',4000,'nRev',20,'plant',true));
    o2 = gLoopNoClear(struct('r0',4000,'r1',4000,'nRev',20,'plant',true));
    ok = isequal(o1.gate, o2.gate);
    d = sprintf('%d sparks first run, %d second run, identical = %d', numel(o1.sparkT), numel(o2.sparkT), ok);
end

function [ok, d] = gapT3()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    cases = {'MAP', [0 120 200 -10 NaN]; 'TPS', [-5 0 100 150 NaN]; 'ECT', [-60 200 NaN]; 'IAT', [-40 150 NaN]};
    bad = {};  nRun = 0;
    for c = 1:size(cases,1)
        for v = cases{c,2}
            in = struct();  in.(cases{c,1}) = @(t) v;                 % constant sensor value for the whole run
            o = gLoop(struct('r0',4000,'r1',4000,'nRev',20,'plant',true,'in',in));
            nRun = nRun + 1;
            good = all(isfinite(o.adv)) && all(o.adv >= -5 - 1e-9) && all(o.adv <= 55) && all(o.gate == 0 | o.gate == 1);
            if ~good, bad{end+1} = sprintf('%s=%g', cases{c,1}, v); end %#ok<AGROW>
        end
    end
    ok = isempty(bad);  d = sprintf('%d runs, %d outside limits %s', nRun, numel(bad), strjoin(bad, ' '));
end

function [ok, d] = gapT4()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    o = gLoop(struct('r0',3000,'r1',3000,'nRev',60,'plant',true,'cam','low','hook',struct('missHold',0.05)));
    ok = numel(o.sparkT) >= 0.4*60/2;
    d = sprintf('%d sparks in 60 revs with cam stuck low, limp=%d (need >= 12; the controller must fall back to firing every TDC and raise limp-home)', numel(o.sparkT), any(o.limp));
end

function [ok, d] = gapT5()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    o = gLoop(struct('r0',3000,'r1',3000,'nRev',60,'plant',true,'cam','high'));
    ok = numel(o.sparkT) >= 0.9*59;
    d = sprintf('%d sparks in 60 revs (expect about 60: wasted spark every revolution)', numel(o.sparkT));
end

function [ok, d] = gapT6()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    o = gLoop(struct('r0',3000,'r1',3000,'nRev',60,'plant',true,'cam','drop5'));
    tEnd = o.t(end);  tDropEnd = tEnd*25/60;
    late = sum(o.sparkT > tEnd*40/60);                                % last 20 revs, firing every 2nd rev -> about 10
    during = sum(o.sparkT > tEnd*19/60 & o.sparkT < tDropEnd);
    ok = late >= 8 && late <= 12;
    d = sprintf('%d sparks in the last 20 revs (expect about 10), %d during the dropout window', late, during);
end

function [ok, d] = gapT7()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    o = gLoop(struct('r0',6000,'r1',6000,'nRev',120,'plant',false,'knock',@(t) 1, 'knockStop', 0.5));
    floorOK = all(o.adv >= -5 - 1e-9);  maxKr = max(o.kr);  krEnd = o.kr(end);
    ok = floorOK && maxKr <= 10 + 1e-9 && krEnd < 0.5;
    d = sprintf('floor kept %d, max retard %.1f deg (limit 10), retard at end %.2f deg', floorOK, maxKr, krEnd);
end

function [ok, d] = gapT8()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    vb = @(t) 12 - 5.5*(t >= 0.10 & t < 0.12) - 8*(t >= 0.20 & t < 0.21);
    o = gLoop(struct('r0',4000,'r1',4000,'nRev',60,'plant',true,'in',struct('Vbat', vb)));
    late = sum(o.sparkT > 0.30);  expect = floor((o.t(end) - 0.30)*4000/60);
    ok = late >= expect - 2 && all(isfinite(o.adv));
    d = sprintf('%d sparks after the last dip, expected about %d', late, expect);
end

function [ok, d] = gapT9()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    names = {'Ipri','Vbat','rpm','trig'};  okAll = true;  info = '';
    for c = 1:4
        clear ign_ctrl;  setappdata(0,'ign_test', struct('Ts',20e-6,'scanHW',false,'dbgSync',true));
        [tt, tr] = gSimpleTrig(3000, 0.25, 20e-6);  g = zeros(size(tt));  I = 0;  Ts = 20e-6;
        for i = 1:numel(tt)
            a = struct('Ipri', I, 'Vbat', 12, 'rpm', 3000, 'trig', tr(i));
            if tt(i) > 0.10 && tt(i) < 0.11, a.(names{c}) = NaN; end
            g(i) = ign_ctrl(tt(i), a.Ipri, a.Vbat, a.rpm, 60, a.trig, NaN, NaN, 20, 80, 30, 1);
            if g(i) > 0.5, I = I + Ts*(12 - 0.64*I)/3.98e-3; else, I = 0; end
        end
        sane = all(g == 0 | g == 1);  nAfter = sum(diff(g(tt > 0.15)) < 0);
        okAll = okAll && sane && nAfter >= 3;
        info = [info sprintf('%s:%d/%d ', names{c}, sane, nAfter)]; %#ok<AGROW>
    end
    ok = okAll;  d = ['gate sane / sparks after recovery: ' info];
end

function [ok, d] = gapT10()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    clear ign_ctrl;  setappdata(0,'ign_test', struct('Ts',10e-6,'scanHW',false));
    lastwarn('');  w0 = warning('off', 'backtrace');
    for k = 0:6, ign_ctrl(k*100e-6, 0, 12, 3000, 60, NaN, NaN, NaN, 20, 80, 30, 1); end
    [~, id] = lastwarn;  warning(w0);
    ok = strcmp(id, 'ign_ctrl:samplePeriod');  d = sprintf('warning id = ''%s''', id);
end

function [ok, d] = gapT11()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    a = gLoop(struct('r0',3000,'r1',6000,'nRev',30,'plant',true));
    b = gLoop(struct('r0',3000,'r1',6000,'nRev',30,'plant',true));
    ok = isequal(a.gate, b.gate);  d = sprintf('%d samples compared', numel(a.gate));
end

function [ok, d] = gapT12()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    if ~hasPl, ok = true; d = 'SKIPPED (pl_* not in base workspace)'; return; end
    kinds = {'dropout',0.8; 'rail',0.8; 'spike',0.5; 'interm',0.8; 'drift',0.5; 'tpsdrift',0.5; 'dual',0.8};
    ns = 10;  parts = {};  ok = true;
    for q = 1:size(kinds,1)
        hit = 0;
        for sd = 1:ns
            P = gSynth(5000 + 37*q + sd);  n = numel(P.t);  k0 = round(0.5*n);
            rng(9000 + 53*q + sd);
            [map, tps] = gFault2(kinds{q,1}, k0, P.map + P.sMap*randn(n,1), P.tps + P.sTps*randn(n,1), P);
            r = ign_ctrl('mlreplay', struct('t', P.t, 'rpm', P.rpm, 'tps', tps, 'map', map, 'cal', ovr));
            on = r.flag | r.noisy;  on(1:k0-1) = false;
            hit = hit + any(on);
        end
        rate = hit/ns;  ok = ok && rate >= kinds{q,2};
        parts{end+1} = sprintf('%s %.0f%% (need %.0f%%)', kinds{q,1}, 100*rate, 100*kinds{q,2}); %#ok<AGROW>
    end
    d = strjoin(parts, ', ');
end

function [ok, d] = gapT13()
hasPl = gHasPl();
if ~hasPl, ok = true; d = 'SKIPPED (pl_* not in base workspace)'; return; end
ovr = gOvr();  seeds = 20000 + (1:40);
[fa, nb, nn, info, mx] = gFaCount(seeds, ovr, 1);          % sensor noise at the model's spec: map_noise 0.3 kPa, tps_noise 0.2 %
fa2 = gFaCount(seeds, ovr, 1.5);                       % informational: 1.5 x spec noise
ok = fa == 0;
d = sprintf('%d false alarms in %d healthy runs (about %.0f min) at spec noise: bias/engine-map flag in %d, noise flag in %d; at 1.5x spec noise: %d. Largest steady-state MAP error vs engine map %.1f kPa (allowed band %g). First: %s', ...
            fa, numel(seeds), numel(seeds)*45/60, nb, nn, fa2, mx, gBand(ovr), strjoin(info(1:min(3, end)), '; '));
end

function [ok, d] = gapT14()
hasPl = gHasPl();  ovr = gOvr();  %#ok<NASGU>
    if ~hasPl, ok = true; d = 'SKIPPED (pl_* not in base workspace)'; return; end
    ns = 10;  hit = 0;  lat = nan(ns,1);
    for sd = 1:ns
        P = gSynth(40000 + sd);  n = numel(P.t);  rng(41000 + sd);
        k0 = round(P.segT*floor(0.5*P.t(end)/P.segT)/P.Ts) + 1;       % start of a ramp between two operating points
        map = P.map + P.sMap*randn(n,1);  tps = P.tps + P.sTps*randn(n,1);
        map(k0:end) = map(k0:end) + 12;
        r = ign_ctrl('mlreplay', struct('t', P.t, 'rpm', P.rpm, 'tps', tps, 'map', map, 'cal', ovr));
        on = r.flag | r.noisy;  on(1:k0-1) = false;
        if any(on), hit = hit + 1;  lat(sd) = P.t(find(on,1)) - P.t(k0); end
    end
    ok = hit/ns >= 0.8;  d = sprintf('MAP +12 kPa starting during a ramp: detected %d/%d, median latency %.2f s', hit, ns, median(lat, 'omitnan'));
end

function [ok, d] = gapT15()
% Same method as test 67 (constant speed, Ts = 100 us, +/- offset from 5 s) with a NEGATIVE offset.
if ~gHasPl() || ~mlHavePrior(), ok = true; d = 'SKIPPED (pl_* not in base workspace)'; return; end
f = mlPriorMapFn();
tpsF = @(t) 20 + 40*(mod(floor(t/1.5), 2) == 1);
mapH = @(t) f(3000, tpsF(t)) + 0.3*sin(2e4*t);
mapF = @(t) mapH(t) - 20*(t >= 5);
Ts = 100e-6;  stop = 9;
oH = mlLoopSlow(3000, stop, Ts, struct('map',mapH, 'tps',tpsF), struct('mlAct',false));
oF = mlLoopSlow(3000, stop, Ts, struct('map',mapF, 'tps',tpsF), struct('mlAct',false));
oO = mlLoopSlow(3000, stop, Ts, struct('map',mapF, 'tps',tpsF), struct('mlAct',true));
m = oH.t > 6 & mod(oH.t, 1.5) > 0.8;
aH = median(oH.adv(m));  aF = median(oF.adv(m));  aO = median(oO.adv(m));
dF = abs(aF - aH);  dO = abs(aO - aH);
if dF < 0.3, ok = true; d = sprintf('SKIPPED (a -20 kPa MAP error moves the advance only %.2f deg here)', dF); return; end
ok = dO <= 0.3*dF;
d = sprintf('3000 rpm, MAP -20 kPa: advance error advisory %.2f deg, mlAct %.2f deg (must be <= 30%% of that)', dF, dO);
end

function [ok, d] = gapT16()
if ~gHasPl(), ok = true; d = 'SKIPPED (pl_* not in base workspace)'; return; end
ovr = gOvr();
if isempty(fieldnames(ovr)), ok = true; d = 'no ml_cal_override / ml_tuned.mat found: defaults in use'; return; end
lim = struct('mlBand', [4 20], 'mlZ', [3 10], 'mlHold', [3 30], 'mlJump', [0.02 0.3]);
f = fieldnames(ovr);  bad = {};
for k = 1:numel(f)
    if isfield(lim, f{k}) && (ovr.(f{k}) < lim.(f{k})(1) || ovr.(f{k}) > lim.(f{k})(2)), bad{end+1} = f{k}; end %#ok<AGROW>
end
[fa, nb, nn, ~, mx] = gFaCount(60000 + (1:30), ovr, 1);
ok = isempty(bad) && fa == 0;
d = sprintf('out-of-range fields: %s; false alarms on 30 held-out healthy runs at spec noise: %d (bias flag %d, noise flag %d); largest MAP error vs engine map %.1f kPa, band %g', gNoneIfEmpty(bad), fa, nb, nn, mx, gBand(ovr));
end

function adv = gCtrlAdv(P, tps, map, act, ovr)
    % run ign_ctrl at the monitor rate (no trigger -> time-based mode) and read the advance it used
    clear ign_ctrl;
    h = struct('Ts', P.Ts, 'scanHW', false, 'dbgSync', true, 'mlAct', act, 'mlOn', true, 'mlPersist', false, 'knockPersist', false);
    f = fieldnames(ovr);  for k = 1:numel(f), h.(f{k}) = ovr.(f{k}); end
    setappdata(0, 'ign_test', h);
    n = numel(P.t);  adv = nan(n,1);
    for i = 1:n
        ign_ctrl(P.t(i), 0, 12, P.rpm(i), map(i), NaN, NaN, NaN, tps(i), 80, 30, 1);
        d = getappdata(0, 'ign_sync');  adv(i) = d.adv;
    end
    rmappdata(0, 'ign_test');
end

function P = gSynth(seed)
    % Held-out version of ml_evaluate's 'synthetic' profile: random operating points, segment length, MAP lag and noise level.
    rng(seed);
    a = double(evalin('base','pl_rpm'));  b = double(evalin('base','pl_throttle'));  c = double(evalin('base','pl_MAP_ratio'));
    a = a(:);  b = b(:);  c = c(:);  r = unique(a);  th = unique(b);
    if max(th) <= 1.5, thP = th*100; else, thP = th; end
    Mm = nan(numel(th), numel(r));  [~, ir] = ismember(a, r);  [~, it] = ismember(b, th);
    Mm(sub2ind(size(Mm), it, ir)) = c*101.3;
    rq = r(sort(randperm(numel(r) - 2, 6) + 1));  tq = thP(sort(randperm(numel(thP) - 1, 6) + 1));
    seq = [];  for k = 1:3, seq = [seq randperm(6)]; end %#ok<AGROW>
    Ts = 0.02;  segT = 2 + 1.5*rand;  rampT = 0.4;  lag = 0.10 + 0.15*rand;
    t = (0:Ts:numel(seq)*segT)';  n = numel(t);  rpmT = zeros(n,1);  tpsT = zeros(n,1);
    for k = 1:n
        s = min(floor(t(k)/segT) + 1, numel(seq));  tin = t(k) - (s-1)*segT;
        cur = [rq(seq(s)) tq(seq(s))];  if s > 1, prv = [rq(seq(s-1)) tq(seq(s-1))]; else, prv = cur; end
        f = min(tin/rampT, 1);  rpmT(k) = prv(1) + f*(cur(1) - prv(1));  tpsT(k) = prv(2) + f*(cur(2) - prv(2));
    end
    mT = interp2(r', thP(:), Mm, min(max(rpmT, r(1)), r(end)), min(max(tpsT, thP(1)), thP(end)));
    map = zeros(n,1);  m = mT(1);  held = m;
    for k = 1:n
        m = m + (mT(k) - m)*Ts/lag;  if mod(k,2) == 1, held = m; end
        map(k) = held;
    end
    P = struct('t', t, 'rpm', rpmT, 'tps', tpsT, 'map', map, 'Ts', Ts, 'segT', segT, 'lag', lag, 'sMap', 0.3, 'sTps', 0.2);   % sensor noise = the model's spec (map_noise 0.3 kPa, tps_noise 0.2 %)
end

function [map, tps] = gFault2(kind, k0, map, tps, P)
    n = numel(map);  idx = (k0:n)';
    switch kind
        case 'dropout',  map(idx) = 0;
        case 'rail',     map(idx) = 120;
        case 'spike',    sp = idx(mod(idx - k0, 100) == 0);  map(sp) = map(sp) + 30;
        case 'interm',   sel2 = idx(rand(numel(idx),1) < 0.10);  map(sel2) = 0;
        case 'drift',    map(idx) = map(idx) + linspace(0, 15, numel(idx))';
        case 'tpsdrift', tps(idx) = tps(idx) + linspace(0, 15, numel(idx))';
        case 'dual',     map(idx) = map(idx) + 10;  tps(idx) = tps(idx) + 10;
        case 'mapoff',   map(idx) = map(idx) + 10;
    end
end

function o = gLoop(sc)
    clear ign_ctrl;  o = gRunLoop(sc);
end

function o = gLoopNoClear(sc)
    o = gRunLoop(sc);                                                  % relies on ign_ctrl's own reset at t <= 0
end

function o = gRunLoop(sc)
% Same idea as ctrlLoop in run_all_tests.m: generated 60-2 trigger, mini RL coil (3.98 mH, 0.64 ohm, saturates at 7 A), but
% with per-signal function handles, a cam model and a knock window, so faults can be injected on any input.
def = struct('plant', true, 'hook', struct(), 'in', struct(), 'cam', 'nan', 'knock', @(t) NaN, 'knockStop', Inf);
f = fieldnames(def);  for j = 1:numel(f), if ~isfield(sc, f{j}), sc.(f{j}) = def.(f{j}); end, end
[te, theta] = gGenCrank(sc.r0, sc.r1, sc.nRev);
mn = (sc.r0 + sc.r1)/2;  Tn = 1/mn;  Ts = min(20e-6, 0.02*Tn);
w = min(0.5*Tn, 0.8*[diff(te) Inf]);  w = max(w, 1.5*Ts);
tt = [0 reshape([te; te + w], 1, [])];  vv = [0 repmat([1 0], 1, numel(te))];
[tt, iu] = unique(tt);  vv = vv(iu);
tg = 0:Ts:(te(end) + 0.01);  tr = interp1(tt, vv, tg, 'previous', 0);
d0 = struct('Vbat', @(t) 12, 'rpm', @(t) mn, 'MAP', @(t) 100, 'TPS', @(t) 50, 'ECT', @(t) 80, 'IAT', @(t) 30, 'enable', @(t) 1);
g = fieldnames(d0);  for j = 1:numel(g), if ~isfield(sc.in, g{j}), sc.in.(g{j}) = d0.(g{j}); end, end
h = struct('dbgSync', true, 'Ts', Ts, 'scanHW', false, 'useAngleSched', true, 'useEngineMaps', true, 'trigOffsetDeg', 0, 'missHold', 1e3, ...
           'mlOn', false, 'knockPersist', false, 'mlPersist', false);
f = fieldnames(sc.hook);  for j = 1:numel(f), h.(f{j}) = sc.hook.(f{j}); end
setappdata(0, 'ign_test', h);
n = numel(tg);
o = struct('t', tg, 'gate', zeros(1,n), 'adv', nan(1,n), 'kr', nan(1,n), 'limp', false(1,n), 'theta', theta, 'sparkT', []);
L = 3.98e-3;  R = 0.64;  I = 0;  gPrev = 0;
for i = 1:n
    t = tg(i);
    cam = gCamValue(sc.cam, theta, t);
    kn = sc.knock(t);  if t > sc.knockStop*te(end), kn = 0; end
    Is = 0;  if sc.plant, Is = I; end
    gt = ign_ctrl(t, Is, sc.in.Vbat(t), sc.in.rpm(t), sc.in.MAP(t), tr(i), cam, kn, sc.in.TPS(t), sc.in.ECT(t), sc.in.IAT(t), sc.in.enable(t));
    d = getappdata(0, 'ign_sync');
    o.gate(i) = gt;  o.adv(i) = d.adv;  o.kr(i) = d.knockRet;  o.limp(i) = d.limp;
    if gt < 0.5 && gPrev > 0.5 && sc.plant, o.sparkT(end+1) = t; end %#ok<AGROW>
    gPrev = gt;
    if sc.plant
        if gt > 0.5, Lc = L;  if I > 7, Lc = 0.12*L; end,  I = I + Ts*(sc.in.Vbat(t) - R*I)/Lc;
        else, I = 0; end
    end
end
end

function c = gCamValue(mode, theta, t)
rev = floor(theta(t)/360);
good = double(mod(rev, 2) == 0);
switch mode
    case 'nan',    c = NaN;
    case 'good',   c = good;
    case 'low',    c = 0;
    case 'high',   c = 1;
    case 'drop5',  if rev >= 20 && rev <= 24, c = 0; else, c = good; end
end
end

function [t, theta] = gGenCrank(rpm0, rpm1, nRev)
mn = (rpm0 + rpm1)/2;  s = (rpm1 - rpm0)/(nRev*60/mn);  k = 1:nRev*60;  k = k(~ismember(mod(k,60), [58 59]));  ang = 6*k;
if s ~= 0, t = (-rpm0 + sqrt(rpm0^2 + 2*s*ang/6))/s; else, t = ang/(6*rpm0); end
theta = @(tt) 6*(rpm0*tt + 0.5*s*tt.^2);
end

function [tg, tr] = gSimpleTrig(rpm, tEnd, Ts)
[te, ~] = gGenCrank(rpm, rpm, ceil(tEnd*rpm/60) + 2);  Tn = 1/rpm;
w = min(0.5*Tn, 0.8*[diff(te) Inf]);  w = max(w, 1.5*Ts);
tt = [0 reshape([te; te + w], 1, [])];  vv = [0 repmat([1 0], 1, numel(te))];
[tt, iu] = unique(tt);  vv = vv(iu);
tg = 0:Ts:tEnd;  tr = interp1(tt, vv, tg, 'previous', 0);
end

function g = gRunDirect(in, hook)
clear ign_ctrl;  setappdata(0, 'ign_test', hook);  n = size(in,1);  g = zeros(n,1);
for i = 1:n, u = num2cell(in(i,:));  g(i) = ign_ctrl(u{:}); end
end

function g = gRunWrap(in, hook)
clear ign_ctrl ign_wrap;  setappdata(0, 'ign_test', hook);  n = size(in,1);  g = zeros(n,1);
for i = 1:n, g(i) = ign_wrap(in(i,:)'); end
end

function ov = gOvr()
ov = struct();
try
    if evalin('base', 'exist(''ml_cal_override'',''var'')'), ov = evalin('base', 'ml_cal_override');
    elseif isfile('ml_tuned.mat'), s = load('ml_tuned.mat');  ov = s.ml_cal_override; end
catch
end
end

function gCleanAll()
clear ign_ctrl ign_wrap;
if isappdata(0, 'ign_test'), rmappdata(0, 'ign_test'); end
end

function s = gNoneIfEmpty(c)
if isempty(c), s = 'none'; else, s = strjoin(c, ','); end
end

% ---- model-consistency tests (read ign_circuit.slx with get_param; the model itself is never changed) ----
function [ok, d] = gapT17()
mdl = 'ign_circuit';
if ~bdIsLoaded(mdl) && isempty(which([mdl '.slx'])), ok = true; d = 'SKIPPED (ign_circuit.slx not on the path)'; return; end
load_system(mdl);  bad = {};
Ts = 1e-5;  try, Ts = evalin('base', 'Ts_ctrl'); catch, end
% 1) Mux order must be the order ign_wrap documents (legacy 10-input: t Ipri Vbat rpm MAP trig TPS ECT IAT enable)
expect = {'Clock','PS-Simulink Converter','Constant','From Workspace1','Sensor_MAP','From Workspace','Sensor_TPS','Sensor_ECT','Sensor_IAT','Constant7'};
nIn = round(str2double(get_param([mdl '/Mux'], 'Inputs')));
pc = get_param([mdl '/Mux'], 'PortConnectivity');
got = arrayfun(@(p) gNormName(p.SrcBlock), pc(1:min(nIn, numel(pc))), 'UniformOutput', false);   % input ports come first; the output port is not part of this list
if numel(got) ~= numel(expect) || ~all(strcmp(got(:), expect(:))), bad{end+1} = ['Mux order: ' strjoin(got(:)', ' | ')]; end %#ok<AGROW>
f = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'MATLABFcn');
if isempty(f) || ~strcmp(get_param(f{1}, 'MATLABFcn'), 'ign_wrap'), bad{end+1} = 'MATLAB Fcn block is not ign_wrap'; end %#ok<AGROW>
for typ = {'ZeroOrderHold', 'UnitDelay'}
    for b = find_system(mdl, 'SearchDepth', 1, 'BlockType', typ{1})'
        try, st = evalin('base', get_param(b{1}, 'SampleTime')); catch, st = NaN; end
        if ~(abs(st - Ts) < 1e-12), bad{end+1} = sprintf('%s sample time %g ~= Ts_ctrl %g', get_param(b{1}, 'Name'), st, Ts); end %#ok<AGROW>
    end
end
if ~strcmp(get_param(mdl, 'SolverType'), 'Fixed-step'), bad{end+1} = 'solver is not fixed-step'; %#ok<AGROW>
else, fs = evalin('base', get_param(mdl, 'FixedStep')); if fs > Ts, bad{end+1} = sprintf('fixed step %g > Ts_ctrl %g', fs, Ts); end, end %#ok<AGROW>
pk = get_param([mdl '/Sensor_Knock'], 'PortConnectivity');
knockWired = any(arrayfun(@(p) ~isempty(p.DstBlock) && all(p.DstBlock > 0), pk));
ok = isempty(bad);
d = sprintf('%s; knock wired into Mux: %d (cam: no input in this model, so tests 75-78 are controller-level only)', gNoneIfEmpty(bad), knockWired);
end

function [ok, d] = gapT18()
% Single-sensor fault injection: every Sensor_* subsystem must have its own fault parameter (its Bias variable), so one sensor can be
% faulted while the others are set to zero error. Note: the bypass switch (fault_mode) is shared by all four sensors, so zero the other
% sensors' parameters (map_off, tps_off, ect_off, iat_off, ...) when injecting a single-sensor fault.
mdl = 'ign_circuit';
if ~bdIsLoaded(mdl) && isempty(which([mdl '.slx'])), ok = true; d = 'SKIPPED (ign_circuit.slx not on the path)'; return; end
load_system(mdl);  v = {};  names = {'Sensor_MAP','Sensor_TPS','Sensor_ECT','Sensor_IAT'};
for k = 1:numel(names)
    b = find_system([mdl '/' names{k}], 'SearchDepth', 1, 'BlockType', 'Bias');
    if ~isempty(b), v{end+1} = get_param(b{1}, 'Bias'); end %#ok<AGROW>
end
ok = numel(v) == numel(names) && numel(unique(v)) == numel(v) && ~any(strcmp(v, 'fault_mode'));
d = sprintf('per-sensor fault parameters: %s; shared bypass switch fault_mode, so zero the other sensors'' parameters for a single-sensor fault', strjoin(v, ', '));
end

function s = gNormName(h)
if isempty(h) || ~ishandle(h) || h <= 0, s = ''; else, s = regexprep(get_param(h, 'Name'), '\s+', ' '); end
end

%% ===================== QUALIFICATION RUN (industry-style DVP&R) =====================
function R = qualRun(waivers)
%QUALRUN  Qualification (QT) run of the ignition controller, organised like an industry DVP&R.
%
%  Call it as  run_all_tests('qual')  or  run_all_tests('qual', waivers).
%
%  Phases (one pass over run_all_tests.m tests, grouped like a design-verification plan):
%    P0 Build verification (smoke)   stop the run if it fails, as a CI/incoming gate would
%    P1 Functional verification      spark timing, energy, dwell, decoding, engine conformity
%    P2 Electrical / environmental   ISO 16750-2 style voltage profiles, temperature trims, tolerance corners
%    P3 Fault injection (FMEA)       sensor / signal / supply faults -> safe state
%    P4 Bounded adaptation           learned retard and dwell trim stay inside their limits, persistence is safe
%    P5 Statistical capability       Monte Carlo spread, Cpk on spark energy and duration, false-alarm soak
%    P6 Interface / SW integrity     wrapper input order, reset, determinism, model wiring
%  Release rules: CRITICAL tests must all PASS (a SKIP is "not verified" and blocks release); MAJOR tests >= 95 % PASS;
%  Cpk >= 1.33 on spark energy and duration; every FAIL that is waived needs a reason and an owner (default example: Aditya).
%  Outputs: dvpr_report.csv (test-level), fmea_coverage.csv (failure-mode coverage), and the decision printed at the end.
%  Not covered here (needs hardware): EMC / ISO 7637 transients, ESD, thermal chamber, vibration, ageing, HIL, vehicle test.
if nargin < 1, waivers = []; end
P = { 'P0','Build verification (smoke)',        'MIL/SIL', [1 27 72 88],                                   'build gate';
      'P1','Functional verification',           'MIL/SIL', [1:8 27:33 36:46 51:62],                        'project spec';
      'P2','Electrical / environmental',        'MIL',     [5 9 10 13 23 24 25 26 28 39 41 49 63 79],      'ISO 16750-2/-4 style';
      'P3','Fault injection (FMEA-driven)',     'MIL/SIL', [11 13 14 20 21 33 44 48 56 65 66 67 74:78 80 83 85], 'ISO 26262-style safe state';
      'P4','Bounded adaptation',                'SIL',     [68 69 70 71 78 86 87],                         'bounded-learning limits';
      'P5','Statistical capability',            'MIL/SIL', [11 12 18 19 24 64 84 87],                      'capability (Cpk)';
      'P6','Interface / software integrity',    'SIL',     [72 73 81 82 88 89],                            'interface spec' };
crit = [4:5 13 14 20 21 23 33 44 48 49 56 58 63 65 66 67 68 71 74 78 79 80 87 72 88 27];   % safety, supply, learning limits and interface order
fmea = { 'MAP sensor offset / gain / stuck / noise',        'wrong spark advance',                  7,5,4, [11 65 83 85 86];
         'TPS sensor fault',                                'wrong tip-in / idle control',          6,4,4, [66 74 83 85];
         'ECT / IAT out of range or open',                  'wrong cold-start trim',                6,4,5, [39 74];
         'Knock sensor stuck high / low',                   'excess retard or undetected knock',    8,3,6, [68 78];
         'Cam signal lost / stuck',                         'no spark or wasted spark',             9,3,6, [75 76 77];
         'Crank signal dropout / noise',                    'timing error or no spark',             9,4,3, [27:33 44 50];
         'Battery sag, under-voltage, load dump',           'weak spark, misfire, stress',          8,5,3, [5 23 49 63 79];
         'Coil over-current / over-dwell',                  'coil or switch damage',                9,3,3, [13 14 21 23];
         'Plug fouled / open / short',                      'low energy or over-voltage',           7,5,3, [18 19 20];
         'Learned table corrupted or stale after restart',  'wrong retard',                         7,3,6, [71 73 87];
         'Wrapper / model interface mismatch',              'wrong inputs, silent',                 8,3,7, [72 81 88 89];
         'NaN / non-finite inputs',                         'undefined gate output',                8,3,5, [74 80] };

% ---- P0 smoke gate: stop here if the build is not fit to test ----
S0 = feval(mfilename, P{1,4});
if any(S0.Result == "FAIL")
    fprintf('\nBUILD REJECTED at P0: fix these before qualification:\n');  disp(S0(S0.Result == "FAIL", {'ID','Test','Detail'}));
    R = struct('released', false, 'reason', 'P0 smoke failed', 'S', S0);  return
end
% ---- everything else, run once ----
rest = setdiff(unique([P{2:end,4}]), P{1,4});
S = [S0; feval(mfilename, rest)];

% ---- test-level report ----
rows = {};
for p = 1:size(P,1)
    for id = P{p,4}
        k = find(S.ID == id, 1);
        if isempty(k), res = "NOT RUN"; nm = ""; det = ""; else, res = S.Result(k); nm = S.Test(k); det = S.Detail(k); end
        sev = 'MAJOR';  if ismember(id, crit), sev = 'CRITICAL'; end
        w = find(arrayfun(@(x) x.id == id, waivers), 1);
        st = char(res);
        if strcmp(st, 'FAIL') && ~isempty(w), st = 'WAIVED'; end
        if strcmp(st, 'SKIP') || strcmp(st, 'NOT RUN'), st = 'NOT VERIFIED'; end
        rows(end+1,:) = {P{p,1}, P{p,2}, P{p,3}, id, char(nm), sev, char(res), st, char(det)}; %#ok<AGROW>
    end
end
D = cell2table(rows, 'VariableNames', {'Phase','PhaseName','Level','ID','Test','Severity','Result','Status','Detail'});
writetable(D, 'dvpr_report.csv');

% ---- Cpk on the Monte Carlo runs (test 12): indicative, the spread is the tolerance corners, not a production line ----
cp = struct('E', NaN, 'T', NaN);
try
    A = readtable('test_all_runs.csv');  A = A(A.ID == 12, :);
    cp.E = cpk(A.E_mJ, 20, []);  cp.T = cpk(A.Tspark_ms, 1, []);                 % lower spec limits: spec.Emin = 20 mJ, spec.Tmin = 1 ms
catch
end

% ---- FMEA coverage ----
F = cell(size(fmea,1), 8);
for r = 1:size(fmea,1)
    ids = fmea{r,6};  stt = D.Status(ismember(D.ID, ids));
    nOk = sum(strcmp(stt, 'PASS') | strcmp(stt, 'WAIVED'));  nAll = numel(ids);
    cov = 'OPEN';  if nOk == nAll, cov = 'VERIFIED'; elseif nOk > 0, cov = 'PARTIAL'; end
    F(r,:) = {fmea{r,1}, fmea{r,2}, fmea{r,3}, fmea{r,4}, fmea{r,5}, fmea{r,3}*fmea{r,4}*fmea{r,5}, mat2str(ids), sprintf('%s (%d/%d)', cov, nOk, nAll)};
end
FT = cell2table(F, 'VariableNames', {'FailureMode','Effect','Severity','Occurrence','Detection','RPN','Tests','Coverage'});
FT = sortrows(FT, 'RPN', 'descend');  writetable(FT, 'fmea_coverage.csv');

% ---- release decision ----
isC = D.Severity == "CRITICAL";  good = D.Status == "PASS" | D.Status == "WAIVED";
critOk = all(good(isC));  majRate = mean(good(~isC));
cpkOk = (isnan(cp.E) || cp.E >= 1.33) && (isnan(cp.T) || cp.T >= 1.33);
noOpenHigh = ~any(startsWith(string(FT.Coverage), "OPEN") & FT.RPN >= 150);
released = critOk && majRate >= 0.95 && cpkOk && noOpenHigh;
fprintf('\n===== QUALIFICATION SUMMARY =====\n');
for p = 1:size(P,1)
    m = D.Phase == P{p,1};
    fprintf('%s %-34s %3d tests: %d pass, %d fail, %d waived, %d not verified\n', P{p,1}, P{p,2}, sum(m), sum(D.Status(m) == "PASS"), sum(D.Status(m) == "FAIL"), sum(D.Status(m) == "WAIVED"), sum(D.Status(m) == "NOT VERIFIED"));
end
fprintf('Critical tests all pass/waived : %s   (%d critical open)\n', yn(critOk), sum(isC & ~good));
fprintf('Major pass rate >= 95 %%         : %s   (%.1f %%)\n', yn(majRate >= 0.95), 100*majRate);
fprintf('Cpk >= 1.33 (energy %.2f, duration %.2f) : %s\n', cp.E, cp.T, yn(cpkOk));
fprintf('No OPEN failure mode with RPN>=150 : %s\n', yn(noOpenHigh));
if ~isempty(waivers), fprintf('Waivers: %s\n', strjoin(arrayfun(@(w) sprintf('test %d (%s, owner %s)', w.id, w.reason, w.owner), waivers, 'UniformOutput', false), '; ')); end
fprintf('DECISION: %s\n', ternary2(released, 'RELEASED for the next verification stage (HIL / bench)', 'NOT RELEASED'));
if any(isC & ~good), disp(D(isC & ~good, {'Phase','ID','Test','Status','Detail'})); end
fprintf('Saved dvpr_report.csv and fmea_coverage.csv. Not covered by this run: EMC / ISO 7637, ESD, thermal, vibration, ageing, HIL, vehicle.\n');
R = struct('released', released, 'D', D, 'FMEA', FT, 'cpk', cp, 'S', S);
end

function c = cpk(x, lsl, usl)
x = x(isfinite(x));  m = mean(x);  sg = std(x);
if isempty(x) || sg == 0, c = NaN; return; end
c = Inf;
if ~isempty(lsl), c = min(c, (m - lsl)/(3*sg)); end
if ~isempty(usl), c = min(c, (usl - m)/(3*sg)); end
end
function s = yn(b), if b, s = 'YES'; else, s = 'NO '; end, end
function s = ternary2(c, a, b), if c, s = a; else, s = b; end, end

function [fa, nBias, nNoise, info, maxErr] = gFaCount(seeds, ovr, k)
% healthy held-out profiles through the ML monitor; k scales the sensor noise (1 = model spec)
fa = 0;  nBias = 0;  nNoise = 0;  info = {};  maxErr = 0;
for sd = seeds
    P = gSynth(sd);  n = numel(P.t);  rng(sd + 1000);
    r = ign_ctrl('mlreplay', struct('t', P.t, 'rpm', P.rpm, 'tps', P.tps + k*P.sTps*randn(n,1), 'map', P.map + k*P.sMap*randn(n,1), 'cal', ovr));
    b = any(r.flag);  z = any(r.noisy);  maxErr = max(maxErr, r.priorErrMax);
    if b || z
        fa = fa + 1;  nBias = nBias + b;  nNoise = nNoise + z;
        info{end+1} = sprintf('seed %d at %.1f s (segment %.1f s, MAP lag %.2f s)', sd, P.t(find(r.flag | r.noisy, 1)), P.segT, P.lag); %#ok<AGROW>
    end
end
end


function best = gTuneMl()
% Grid search of the ML monitor settings. Training profiles (seeds 101-112 healthy, 201-208 faulted) are separate from the
% profiles used by tests 84 and 87 (seeds 20001+ and 60001+), so those tests validate the result on unseen data.
if ~gHasPl(), error('test(''tune'') needs pl_rpm / pl_throttle / pl_MAP_ratio from Engine_model.m in the base workspace'); end
bands = [6 8 10 12 14];  Zs = [4 5 6];  holds = [5 10];  jumps = [0.06 0.10];
kinds = {'mapoff', 'dropout', 'drift', 'dual'};
best = struct();  bestScore = -Inf;  nTry = 0;
for b = bands
 for z = Zs
  for h = holds
   for jp = jumps
    o = struct('mlBand', b, 'mlZ', z, 'mlHold', h, 'mlJump', jp);  nTry = nTry + 1;
    if gFaCount(101:112, o, 1) > 0 || gFaCount(101:112, o, 1.5) > 0, continue; end     % zero false alarms, also with 1.5 x noise as margin
    hit = 0;  tot = 0;
    for sd = 201:208
        for q = 1:numel(kinds)
            P = gSynth(sd);  n = numel(P.t);  k0 = round(0.5*n);  rng(sd*10 + q);
            [map, tps] = gFault2(kinds{q}, k0, P.map + P.sMap*randn(n,1), P.tps + P.sTps*randn(n,1), P);
            r = ign_ctrl('mlreplay', struct('t', P.t, 'rpm', P.rpm, 'tps', tps, 'map', map, 'cal', o));
            on = r.flag | r.noisy;  on(1:k0-1) = false;
            hit = hit + any(on);  tot = tot + 1;
        end
    end
    score = hit/tot;
    if score > bestScore, bestScore = score;  best = o;  best.detRate = score; end
   end
  end
 end
end
if isfield(best, 'mlBand')
    ml_cal_override = rmfield(best, 'detRate');                       %#ok<NASGU>
    assignin('base', 'ml_cal_override', ml_cal_override);  save('ml_tuned.mat', 'ml_cal_override');
    fprintf('Tuned (%d settings tried): mlBand %g, mlZ %g, mlHold %g, mlJump %g -> detection %.0f %% on training faults, zero false alarms on training profiles.\nSaved ml_tuned.mat. Now run test([84 87]) to validate on held-out profiles.\n', ...
            nTry, best.mlBand, best.mlZ, best.mlHold, best.mlJump, 100*best.detRate);
else
    fprintf('No setting in the grid gave zero false alarms on the training profiles (also at 1.5 x noise). The monitor logic itself needs work (see the ML monitor in ign_ctrl.m), not just its thresholds.\n');
end
end


function b = gBand(ovr)
if isfield(ovr, 'mlBand'), b = ovr.mlBand; else, b = 8; end      % default cal.mlBand
end
