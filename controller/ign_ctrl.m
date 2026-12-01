function gate = ign_ctrl(t, Ipri, Vbat, rpm, map_kPa, trig, cam, knock, tps, ect, iat, enable)
%==========================================================================================================
%  MODULE      : IGN_CTRL  -  Ignition Coil Driver, Application Software Component (ASW)
%  PROJECT     : TVS Apache RTR 160 4V  -  single-cylinder, coil-on-plug, wasted-spark capable
%  VERSION     : 2.4.0            STATUS : simulation release (not certified, not hardware-tested)
%  TASK        : 10 us fixed-rate task (cal.Ts); output held between ticks.  Execution model = Interpreted MATLAB Fcn
%                behind a Unit Delay of Ts (see ign_wrap.m).
%  DESIGN RULES: no dynamic allocation per tick, all tunables in ign_cal(), all state in persistents (RAM image),
%                every fault latched into a DTC counter, fail-safe output = gate 0 (coil off).
%
%  SOFTWARE ARCHITECTURE (layers, top = highest)
%    L4  DIAGNOSTICS & SAFETY   DTC latch, misfire monitor, limp-home, MAP plausibility (ML monitor)
%    L3  ENGINE MANAGEMENT      spark map, voltage-demand current target, ECT/IAT/idle/cranking/tip-in/knock trims
%    L2  IGNITION DRIVER        dwell scheduling (angle domain), dwell table + learned trim, charge state machine
%    L1  SIGNAL PROCESSING      60-2 crank decoder, tooth-based speed estimate, cam phase, ADC conditioning
%    L0  HARDWARE ABSTRACTION   adcQuant (10-bit ADC model), hwScan (plant values), test hooks
%    CAL ign_cal()              single calibration set (flash image equivalent)
%
%  INPUT SIGNALS   name     unit    source (ECU pin equivalent)
%    t        s        simulation / system time
%    Ipri     A        primary current sense (shunt + ADC channel, 0..cal.IfsADC)
%    Vbat     V        battery voltage (KL30 divider + ADC, 0..cal.VfsADC)
%    rpm      1/min    engine speed (fallback when no crank signal)
%    map_kPa  kPa      manifold absolute pressure sensor      (optional, NaN = not fitted -> v1 behaviour)
%    trig     0/1      60-2 crank wheel, hall/VR conditioned  (optional, NaN = time-based scheduling)
%    cam      0/1      cam phase sensor, 1 = firing TDC window (optional, NaN = wasted spark on every TDC)
%    knock    0/1|amp  knock sensor level                     (optional)
%    tps      %        throttle position sensor               (optional)
%    ect      degC     engine/head temperature sensor         (optional)
%    iat      degC     intake air temperature sensor          (optional)
%    enable   0/1      kill switch / side-stand / neutral-clutch interlock, 1 = ignition allowed (optional)
%  OUTPUT          gate     0/1     low-side driver command (0 = coil off)
%
%  STATE MACHINE   ST_ARMED(0) -> ST_CHARGE(1) -> ST_DONE(2, spark delivered) ;  any state -> ST_FAULT(3)
%
%  DIAGNOSTIC TROUBLE CODES (latched counters in appdata 'ign_dtc', vector index = DTC number)
%    DTC 1  UNDERVOLT          battery below cal.VbatMin (self-releasing)
%    DTC 2  OVERCURRENT        sensed primary current >= cal.Ilimit
%    DTC 3  DWELL_TIMEOUT      charge longer than cal.tDwellMax
%    DTC 4  MODEL_CUTOFF       sensor-independent current model reached kEst * target
%    DTC 5  SENSOR_IMPLAUSIBLE current sensor reads far below the model (stuck low / open)
%  Sync loss (no gap within 59 teeth) -> time-based scheduling for that revolution; sustained loss -> limp-home.
%
%  FEATURES   1 2-D spark map (rpm x MAP)          2 voltage-demand dwell / current target (cal.Vavail is ASSUMED)
%             3 crank-angle scheduling              4 dwell look-up table + learned per-Vbat trim
%             5 knock retard + learned knock map    6 misfire monitor, limp-home, rev limiter, enable cut
%             7 ML MAP-sensor monitor (advisory)    8 ECT/IAT/idle/cranking/tip-in corrections
%
%  DIAGNOSTIC / TEST INTERFACE (appdata on root 0)
%    'ign_diag'   per-spark: adv, Itgt, Vreq, rpm, errDeg, dwell, trim          'ign_health'  per revolution
%    'ign_dtc'    DTC counters + last fault                                      'ign_sync'    decoder state (cal.dbgSync)
%    'ign_ml'     MAP monitor state                                              'ign_test'    calibration overrides (run_all_tests.m)
%
%  REVISION HISTORY
%    v1.0  fixed-dwell RL formula, 1-D advance table
%    v2.0  engine-aware: 2-D spark map, voltage-demand dwell, crank-angle scheduling
%    v2.1  dwell look-up table + learned trim;  v2.2 knock / misfire / limp-home / rev limiter
%    v2.3  ECT/IAT/TPS trims, learned knock map, ML MAP monitor;  under-voltage lockout self-releases
%    v2.4  firmware-style structure: named states and DTCs, DTC latch, layered sections
%==========================================================================================================
persistent state tOn cycPrev lastTick gateOut fault Imeas cal ...
           trigPrev tEdge perPrev toothIdx syncOK wEst thetaTooth fireRev camLowCnt camHighCnt camFault trimTab tPredUsed VbcUsed cumNow cumBuf tBuf knockRet missCnt goodCnt limp tSync tsWarn ml tpsPrev tTps tipRet knockLrn tipGain knockDirty tSave dtc

%% ===== [L0] UTILITY / SERVICE CALLS =====
% utility call: ign_ctrl('scan', modelName, 0, 0) returns the scanned plant values ----------
if ischar(t)
    if strcmp(t, 'clearknock')                           % ign_ctrl('clearknock') deletes the saved learned knock map
        if isfile('ign_knock_map.mat'), delete('ign_knock_map.mat'); end
        gate = 0;  return
    end
    if strcmp(t, 'mlreplay')                             % R = ign_ctrl('mlreplay', S): run the MAP monitor offline on recorded signals (used by ml_evaluate)
        gate = mlReplay(Ipri);  return
    end
    if strcmp(t, 'clearml')                              % ign_ctrl('clearml') deletes the saved healthy-MAP table
        if isfile('ign_ml_map.mat'), delete('ign_ml_map.mat'); end
        gate = 0;  return
    end
    gate = hwScan(Ipri);  return
end

%% ===== [0] CONSTANTS (named states and trouble codes, no magic numbers) =====
ST_ARMED = 0;  ST_CHARGE = 1;  ST_DONE = 2;  ST_FAULT = 3;
DTC_NONE = 0;  DTC_UNDERVOLT = 1;  DTC_OVERCURRENT = 2;  DTC_DWELL_TIMEOUT = 3;  DTC_MODEL_CUTOFF = 4;  DTC_SENSOR_IMPLAUSIBLE = 5;

%% ===== [L0] INPUT DEFAULTS (unwired optional inputs = NaN) =====
if nargin < 5 || isempty(map_kPa), map_kPa = NaN; end
if nargin < 6 || isempty(trig),    trig    = NaN; end
if nargin < 7 || isempty(cam),     cam     = NaN; end
if nargin < 8 || isempty(knock),   knock   = NaN; end
if nargin < 9 || isempty(tps),     tps     = NaN; end     % throttle position [%]
if nargin < 10 || isempty(ect),    ect     = NaN; end     % engine (coolant/head) temperature [degC]
if nargin < 11 || isempty(iat),    iat     = NaN; end     % intake air temperature [degC]
if nargin < 12 || isempty(enable), enable  = NaN; end     % ignition enable: kill switch / side-stand / neutral-clutch logic, 1 = allowed

%% ===== [L0] INITIALISATION (power-up / new simulation run) =====
if isempty(state) || (t <= 0 && lastTick > 0)   % first call or new simulation run (a rejected solver step must NOT reset the controller)
    state = ST_ARMED;  tOn = 0;  cycPrev = -1;  lastTick = -1;
    gateOut = 0; fault = DTC_NONE;  Imeas = 0;  dtc = zeros(1, 5);   % RAM image: DTC counters cleared at power-up
    trigPrev = 0; tEdge = -1; perPrev = NaN; toothIdx = 0; syncOK = false; wEst = NaN;
    thetaTooth = 0; fireRev = true; tPredUsed = NaN; VbcUsed = NaN;
    camLowCnt = 0; camHighCnt = 0; camFault = false;
    cal = ign_cal();
    tpsPrev = NaN; tTps = NaN; tipRet = 0;                % tip-in retard state
    knockLrn = zeros(numel(cal.mapTab), numel(cal.rpmTab2));   % learned knock retard per (MAP, rpm) cell [deg]
    tipGain = 1;  knockDirty = false;  tSave = 0;          % tip-in gain (learned), save bookkeeping
    if cal.knockPersist, [knockLrn, tipGain] = knockLoad(cal, knockLrn, tipGain); end   % learned knock map survives between runs
    ml  = mlInit(cal);  if cal.mlPersist, ml = mlLoad(cal, ml); end   % healthy-MAP table learned in earlier runs                                    % ML sensor monitor: learned healthy-MAP table
    trimTab = zeros(size(cal.dwVb));                      % learned dwell trim per Vbat bin [s]
    knockRet = 0; missCnt = 0; goodCnt = 0; limp = false; tSync = 0; tsWarn = false;
    cumNow = 0; cumBuf = nan(1, cal.nAvg + 1); tBuf = nan(1, cal.nAvg + 1);   % tooth angle/time history for the speed estimate
end

%% ===== [L0] TASK SCHEDULER (fixed rate) =====
if lastTick >= 0 && (t - lastTick) < cal.Ts - 1e-9      % (tolerance: float time steps)
    gate = gateOut;  return
end
if lastTick >= 0 && ~tsWarn && (t - lastTick) > 1.2*cal.Ts      % block is called slower than the controller period
    tsWarn = true;
    warning('ign_ctrl:samplePeriod', ['ign_ctrl is called every %.3g s but cal.Ts = %.3g s. Set the Unit Delay sample time ' ...
            'and the solver max step to Ts_ctrl (= cal.Ts).'], t - lastTick, cal.Ts);
end
lastTick = t;

%% ===== [L0] TEST HOOK: current-sense fault injection (inactive unless set) =====
if cal.sStuck ~= 0 || cal.sGain ~= 1 || cal.sOff ~= 0 || cal.sNoise > 0
    Ipri = (1 - cal.sStuck)*(cal.sGain*Ipri + cal.sOff + cal.sNoise*randn);
end

%% ===== [L1] INPUT CONDITIONING (10-bit ADC model) =====
Imeas = adcQuant(Ipri, cal.IfsADC, cal.adcBits);
Vb    = adcQuant(Vbat, cal.VfsADC, cal.adcBits);
Vb    = max(Vb, 1);

engAware  = ~isnan(map_kPa) && cal.useEngineMaps;
angleMode = ~isnan(trig)    && cal.useAngleSched;

%% ===== [L1] CRANK DECODER (60-2): TDC reference from the gap, speed from the teeth =====
newRev = false;
if angleMode
    hi = trig > 0.5;
    if hi && ~trigPrev                                      % rising edge = a tooth
        tm = t + cal.edgeJitter*(rand - 0.5);                % tooth timestamp (test hook: edge-timing jitter)
        glitch = tEdge >= 0 && ~isnan(perPrev) && (tm - tEdge) < cal.glitchFrac*perPrev;   % too soon after the last tooth = noise
        if ~glitch
        if tEdge >= 0
            per = tm - tEdge;
            if ~isnan(perPrev) && per > cal.gapRatio*perPrev     % missing-tooth gap: 3 tooth pitches
                newRev = true;  toothIdx = 0;  syncOK = true;  cumNow = cumNow + 3*cal.toothDeg;
            elseif syncOK && ~isnan(perPrev) && per > cal.missRatio*perPrev     % one tooth missing: count it
                toothIdx = toothIdx + 2;  cumNow = cumNow + 2*cal.toothDeg;  perPrev = per/2;
                if toothIdx > 58, syncOK = false; end
            elseif syncOK
                toothIdx = toothIdx + 1;  cumNow = cumNow + cal.toothDeg;  perPrev = per;
                if toothIdx > 58, syncOK = false; end            % no gap seen: sync lost
            else
                perPrev = per;  cumNow = cumNow + cal.toothDeg;
            end
        end
        % speed from the last nAvg tooth intervals (averages out the Ts timing quantisation of the edges)
        cumBuf = [cumBuf(2:end) cumNow];  tBuf = [tBuf(2:end) tm];
        if ~isnan(cumBuf(1)), wEst = (cumBuf(end) - cumBuf(1))/(tBuf(end) - tBuf(1)); end
        tEdge = tm;
        thetaTooth = cal.toothDeg*toothIdx + cal.trigOffsetDeg;  % deg after the TDC reference
        if syncOK && toothIdx == cal.camSampleTooth
            if isnan(cam)                                     % no cam input: fire at every TDC
                camLowCnt = 0;  camHighCnt = 0;  fireRev = true;
            else
                % The cam level alternates every revolution on a working 4-stroke engine, so the same level for camStuckRevs
                % samples in a row means the signal is stuck or lost. Then fire at every TDC (wasted spark is harmless,
                % a silent ignition is not) and request limp-home.
                if cam > 0.5, camHighCnt = camHighCnt + 1;  camLowCnt = 0; else, camLowCnt = camLowCnt + 1;  camHighCnt = 0; end
                camFault = camLowCnt >= cal.camStuckRevs || camHighCnt >= cal.camStuckRevs;
                fireRev = camFault || cam > 0.5;             % cam level tells firing TDC from exhaust TDC
            end
        end
        end   % ~glitch
    end
    trigPrev = hi;
end
if angleMode && syncOK && tEdge >= 0 && (t - tEdge) > cal.trigTimeout, syncOK = false; end   % crank signal lost
useAngle = angleMode && syncOK && ~isnan(wEst);
if syncOK, tSync = t; end

%% ===== [L1] ENGINE SPEED SELECTION =====
if useAngle, rpmUse = wEst/6; else, rpmUse = rpm; end

%% ===== [L4] ML SENSOR MONITOR: online-learned healthy MAP table (virtual sensor) + anomaly detector ----------
% Learns MAP = f(rpm, TPS) while the sensor looks healthy; flags a MAP sensor that later disagrees with what it learned
% (offset, gain error, stuck) or one that becomes noisy; checks it against the engine's steady-state MAP map (pl_* export);
% attributes a MAP/TPS disagreement to the sensor that jumped. ADVISORY by default: only sets diagnostics (appdata 'ign_ml'). With cal.mlAct = true it
% also replaces map_kPa by the learned value while the fault flag is set.
if cal.mlOn && ~isnan(map_kPa) && ~isnan(tps)
    [ml, mapVirt, mapBad] = mlMonitor(ml, t, rpmUse, tps, map_kPa, cal);
    if cal.mlAct && mapBad
        whoNow = ml.who;  if ml.noisy, whoNow = 1; end          % who: 1 = MAP, 2 = TPS, 3 = unresolved (nothing is replaced)
        if whoNow == 1 && ~isnan(mapVirt)
            map_kPa = mapVirt;                                   % virtual MAP: learned bin value (or the engine's steady-state map)
        elseif whoNow == 2 && ml.pr.ok
            tpsV = mlPriorTps(ml.pr, rpmUse, map_kPa);  if ~isnan(tpsV), tps = tpsV; end   % virtual TPS from MAP + rpm
        end
    end
    if cal.mlPersist && ml.pr.ok && ~mapBad && ml.nl ~= ml.nlSaved && (t - ml.tSave) >= cal.mlSaveT      % rate-limited, never saves while a fault is flagged
        mlSave(cal, ml);  ml.nlSaved = ml.nl;  ml.tSave = t;
    end
end

%% ===== [L3] ENGINE MANAGEMENT: spark advance and primary-current target =====
if engAware
    mapC  = min(max(adcQuant(map_kPa, cal.MfsADC, cal.adcBits), cal.mapTab(1)), cal.mapTab(end));
    rpmE  = min(max(rpmUse, cal.rpmTab2(1)), cal.rpmTab2(end));
    adv   = interp2(cal.rpmTab2, cal.mapTab, cal.advMap, rpmE, mapC);            % deg BTDC
    Vreq  = 1e3*interp2(cal.rpmTab2, cal.mapTab, cal.VbdMap, rpmE, mapC);        % V, required breakdown voltage
    Itg0  = min(max(cal.Itgt*cal.kMargin*Vreq/cal.Vavail, cal.ItgtMin), cal.Itgt);
else
    rpmC  = min(max(rpmUse, cal.rpmTab(1)), cal.rpmTab(end));
    adv   = interp1(cal.rpmTab, cal.advTab, rpmC);                               % deg BTDC (v1 table)
    Vreq  = NaN;
    Itg0  = cal.Itgt;
end
% ECU corrections as on a production bike: temperature trims, idle spark control, cranking advance
if ~isnan(ect)
    ectC = min(max(ect, cal.ectTab(1)), cal.ectTab(end));
    if cal.useAdvTables && engAware, adv = adv + interp2(cal.ectTab, cal.ectMapBp, cal.ectMapAdv, ectC, mapC);   % 2-D: ECT x load
    else,                            adv = adv + interp1(cal.ectTab, cal.ectAdv, ectC); end
end
if ~isnan(iat), adv = adv + interp1(cal.iatTab, cal.iatAdv, min(max(iat, cal.iatTab(1)), cal.iatTab(end))); end
if ~isnan(tps) && tps < cal.tpsIdle && rpmUse < cal.idleMaxRpm        % idle: spark trims speed (fast torque reserve)
    idleT = cal.idleRpm;                                % idle speed target, raised when cold (fast idle)
    if cal.useAdvTables && ~isnan(ect), idleT = interp1(cal.idleEctTab, cal.idleRpmTab, min(max(ect, cal.idleEctTab(1)), cal.idleEctTab(end))); end
    adv = adv + min(max(cal.kIdle*(idleT - rpmUse), -cal.idleAdvMax), cal.idleAdvMax);
end
% tip-in retard: throttle opening rate (dTPS/dt) -> temporary spark retard against knock/torque spikes, decays when steady
if cal.useAdvTables && ~isnan(tps)
    if isnan(tTps), tTps = t;  tpsPrev = tps; end
    if t - tTps >= cal.tipTs
        dT = (tps - tpsPrev)/(t - tTps);  tpsPrev = tps;  tTps = t;
        tipRet = max(interp1(cal.tipTab, cal.tipRetTab, min(max(dT, cal.tipTab(1)), cal.tipTab(end))), tipRet*cal.tipDecay);
    end
    adv = adv - tipRet*tipGain;                          % tipGain is learned from knock events (below)
end
if rpmUse < cal.crankRpm
    adv = cal.crankAdv;  Itg0 = cal.Itgt;
    if cal.useAdvTables && ~isnan(ect), adv = adv + interp1(cal.crankEctTab, cal.crankAdvOff, min(max(ect, cal.crankEctTab(1)), cal.crankEctTab(end))); end   % cold start: more advance
end   % cranking: fixed advance, full charge
adv = adv - knockRet;                                   % knock retard (fast, global)
if cal.useAdvTables && engAware, adv = adv - interp2(cal.rpmTab2, cal.mapTab, knockLrn, rpmE, mapC); end   % learned knock retard of this (MAP, rpm) cell
if limp, adv = min(adv, cal.limpAdv);  Itg0 = cal.Itgt; end
adv = max(adv, cal.advFloor);
Tcyc   = 120/max(rpmUse, 1);                           % s per 720 deg

%% ===== [L4] PER-REVOLUTION TASK: re-arm, misfire monitor, knock control, limp-home =====
rearm = false;
if useAngle
    rearm = newRev;
else
    cyc = floor(t/Tcyc);
    if cyc ~= cycPrev, cycPrev = cyc;  rearm = true; end
end
if rearm
    % MISFIRE: a firing revolution that ended without a completed charge/spark event (fault, lockout or no start)
    if t > cal.missHold && fireRev
        if state == ST_DONE, missCnt = max(missCnt - 1, 0);  goodCnt = goodCnt + 1;
        else,           missCnt = missCnt + 1;         goodCnt = 0;  end
    end
    % KNOCK: retard on a knock event, recover slowly when quiet (knock = sensor level 0/1 or amplitude)
    if ~isnan(knock)
        if cal.useAdvTables && engAware
            kI = round(interp1(cal.mapTab, 1:numel(cal.mapTab), mapC));  kJ = round(interp1(cal.rpmTab2, 1:numel(cal.rpmTab2), rpmE));
        else
            kI = 0;  kJ = 0;
        end
        kOld = 0;  if kI > 0, kOld = knockLrn(kI,kJ); end
        if cal.useAdvTables                              % tip-in gain: knock during a tip-in -> more retard, clean tip-ins -> less
            if knock > cal.knockThr && tipRet > 0.1
                tipGain = min(tipGain + cal.tipLrnUp, cal.tipGainMax);  knockDirty = true;
            elseif knock <= cal.knockThr && tipRet*tipGain > 0.5
                tipGain = max(tipGain - cal.tipLrnDn, cal.tipGainMin);  knockDirty = true;
            end
        end
        if knock > cal.knockThr
            knockRet = min(knockRet + cal.knockStep, cal.knockMax);
            if kI > 0, knockLrn(kI,kJ) = min(knockLrn(kI,kJ) + cal.knockLrnStep, cal.knockLrnMax); end   % remember this cell
        else
            knockRet = max(knockRet - cal.knockRec, 0);
            if kI > 0, knockLrn(kI,kJ) = max(knockLrn(kI,kJ) - cal.knockLrnRec, 0); end                  % slow recovery, only while running in the cell
        end
        if kI > 0 && knockLrn(kI,kJ) ~= kOld, knockDirty = true; end
    end
    if cal.knockPersist && knockDirty && (t - tSave) >= cal.knockSaveT                                   % write the learned map to disk (rate-limited)
        knockSave(cal, knockLrn, tipGain);  knockDirty = false;  tSave = t;
    end
    % LIMP-HOME: repeated misfires or lost crank sync -> safe advance, full charge, reduced rev limit
    if missCnt >= cal.missLimit || (angleMode && ~syncOK && (t - tSync) > cal.syncLossT) || camFault, limp = true; end
    if limp && ~camFault && goodCnt >= cal.limpExit && (~angleMode || syncOK), limp = false; missCnt = 0; end
    setappdata(0, 'ign_health', struct('t', t, 'missCnt', missCnt, 'limp', limp, 'knockRet', knockRet));
    state = ST_ARMED;  fault = DTC_NONE;
end

%% ===== [L2] DWELL: look-up table + learned trim (v2 modes) or RL formula (v1 behaviour) ----------
Iinf   = Vb/cal.Rtot;
useTab = cal.useDwellTable && (engAware || angleMode);
if useTab
    Vbc  = min(max(Vb, cal.dwVb(1)), cal.dwVb(end));
    % time available between the start of the revolution and the spark
    if useAngle, tAvail = (360 - adv - cal.thMinStart)/max(wEst, 1);
    else,        tAvail = Tcyc*(360 - adv)/720; end
    tLim   = min(tAvail, cal.tDwellMax);
    dRow   = 1e-3*interp1(cal.dwVb, cal.dwTab', Vbc);                 % dwell [s] at this Vbat for every current row
    ItgAv  = interp1(dRow, cal.dwI, tLim, 'linear', 'extrap');        % largest current deliverable within tLim
    ItgAv  = min(max(ItgAv, cal.dwI(1)), cal.dwI(end));
    Itg    = min([Itg0, 0.95*Iinf, ItgAv]);                           % target reachable, in time, at this Vbat
    tTab   = 1e-3*interp2(cal.dwVb, cal.dwI, cal.dwTab, Vbc, min(max(Itg, cal.dwI(1)), cal.dwI(end)));
    trim   = interp1(cal.dwVb, trimTab, Vbc);
    tDwell = tTab + trim;
else
    Itg    = min(Itg0, 0.95*Iinf);                         % target reachable at this Vbat
    tDwell = -(cal.Ltot/cal.Rtot)*log(1 - Itg/Iinf);
end
tDwell = min(max(tDwell, cal.tDwellMin), cal.tDwellMax);

%% ===== [L2] CHARGE START: by crank angle (new) or by time (v1) ----------
if useAngle
    thNow   = thetaTooth + wEst*(t - tEdge);           % deg after the TDC reference
    thSpk   = 360 - adv;                               % desired spark angle (deg after the reference TDC)
    thStart = max(thSpk - wEst*tDwell, cal.thMinStart);
    startNow = fireRev && toothIdx >= cal.camSampleTooth && thNow >= thStart;
else
    tCycStart = floor(t/Tcyc)*Tcyc;
    tSpk   = Tcyc*(360 - adv)/720;                     % spark offset in cycle
    tStart = max(tCycStart + tSpk - tDwell, tCycStart);
    startNow = t >= tStart;
end

%% ===== [L3] REV LIMITER / ENABLE CUT =====
if (~isnan(enable) && enable < 0.5) || rpmUse > cal.rpmCut || (limp && rpmUse > cal.limpRpm), startNow = false; end

%% ===== [L2] DELAY-COMPENSATED SWITCH-OFF CURRENT =====
dIdt   = max(Vb - cal.Rtot*Imeas, 0)/cal.Ltot;         % A/s
ItgEff = Itg - dIdt*cal.Tdelay;

%% ===== [L2] IGNITION STATE MACHINE =====
% ST_ARMED, ST_CHARGE, ST_DONE (spark delivered), ST_FAULT
stPrev = state;                                         % state before this tick (for DTC edge detection)
switch state
    case ST_ARMED
        if Vb < cal.VbatMin
            fault = DTC_UNDERVOLT;  state = ST_FAULT;                     % under-voltage lockout
        elseif startNow
            state = ST_CHARGE;  tOn = t;  tPredUsed = tDwell;  VbcUsed = Vb;
        end
    case ST_CHARGE
        tCh = t - tOn;
        % current predicted from Vbat and charge time only (does not use the sensor)
        Iest = Iinf*(1 - exp(-tCh*cal.Rtot/cal.Ltot));
        if Imeas >= cal.Ilimit
            fault = DTC_OVERCURRENT;  state = ST_FAULT;                     % over-current cut-off
        elseif Iest > cal.IplausMin && Imeas < cal.kPlaus*Iest
            fault = DTC_SENSOR_IMPLAUSIBLE;  state = ST_FAULT;                     % sensor implausible (stuck low / open)
        elseif Iest >= cal.kEst*Itg
            fault = DTC_MODEL_CUTOFF;  state = ST_FAULT;                     % sensor-independent cut-off
        elseif tCh >= cal.tDwellMax
            fault = DTC_DWELL_TIMEOUT;  state = ST_FAULT;                     % dwell timeout
        elseif tCh >= cal.tDwellMin && Imeas >= ItgEff
            state = ST_DONE;                           % normal switch-off = spark
            errDeg = NaN;
            if useAngle, errDeg = thNow - thSpk; end   % + = spark late
            if useTab && ~isnan(tPredUsed) && tPredUsed > cal.tDwellMin && tPredUsed < cal.tDwellMax
                % learn: spread (actual charge time - predicted) over the two neighbouring Vbat bins
                e   = tCh - tPredUsed;
                vbc = min(max(VbcUsed, cal.dwVb(1)), cal.dwVb(end));
                j   = min(find(cal.dwVb <= vbc, 1, 'last'), numel(cal.dwVb) - 1);
                fr  = (vbc - cal.dwVb(j))/(cal.dwVb(j+1) - cal.dwVb(j));
                trimTab(j)   = min(max(trimTab(j)   + cal.kLearn*(1-fr)*e, -cal.trimMax), cal.trimMax);
                trimTab(j+1) = min(max(trimTab(j+1) + cal.kLearn*fr*e,     -cal.trimMax), cal.trimMax);
            end
            setappdata(0, 'ign_diag', struct('t', t, 'adv', adv, 'Itgt', Itg, 'Vreq', Vreq, 'rpm', rpmUse, ...
                'errDeg', errDeg, 'dwell_ms', 1e3*tCh, 'dwell_pred_ms', 1e3*tPredUsed, 'trim_us', 1e6*mean(trimTab), ...
                'angleMode', useAngle, 'dwellTable', useTab, 'knockRet', knockRet, 'missCnt', missCnt, 'limp', limp));
        end
    case ST_FAULT
        % under-voltage lockout releases as soon as the battery is back (the first sample after a Unit Delay is 0 V
        % and must not cost a whole engine cycle); every other fault holds until the next re-arm
        if fault == DTC_UNDERVOLT && Vb >= cal.VbatMin, state = ST_ARMED;  fault = DTC_NONE; end
    otherwise
        % hold off until next cycle
end

%% ===== [L4] DTC LATCH: count every transition into ST_FAULT =====
if state == ST_FAULT && stPrev ~= ST_FAULT && fault >= 1 && fault <= numel(dtc)
    dtc(fault) = dtc(fault) + 1;
    setappdata(0, 'ign_dtc', struct('t', t, 'last', fault, 'count', dtc));
end

%% ===== [L2] OUTPUT DRIVER =====
if cal.dbgSync, setappdata(0, 'ign_sync', struct('syncOK', syncOK, 'wEst', wEst, 'toothIdx', toothIdx, 'adv', adv, 'knockRet', knockRet, 'limp', limp, 'missCnt', missCnt, 'Itg', Itg)); end
gateOut = double(state == ST_CHARGE);    % fail-safe: gate is 1 only while charging
gate    = gateOut;
end

%% ============================================================================================================
%%  CAL  CALIBRATION SET  (flash image equivalent: every tunable lives here)
%% ============================================================================================================
function cal = ign_cal()
%IGN_CAL  @brief Returns the calibration struct. @return cal  all tunables, SI units unless noted.
% ---- calibration (all units SI unless noted) ----
cal.Ts       = 10e-6;            % s, controller task period. MUST equal the Unit Delay sample time in front of the Interpreted MATLAB Fcn block
try, if evalin('base', 'exist(''Ts_ctrl'',''var'')'), cal.Ts = evalin('base', 'Ts_ctrl'); end, catch, end   % single source of truth: Ts_ctrl in the base workspace
cal.Itgt     = 6.2;              % A, switch-off current target (maximum target)
cal.Ilimit   = 9.0;              % A, hard over-current cut-off
cal.kEst     = 1.3;              % -, sensor-independent cut-off at kEst * target (model-predicted current)
cal.IplausMin = 2.0;             % A, model current above which the sensor must show something
cal.kPlaus   = 0.25;             % -, sensor must read at least this fraction of the model current
cal.Ltot     = 3.98e-3;          % H, primary inductance (unsaturated): Lm 3.8 mH + Leq 0.18 mH
cal.Rtot     = 0.64;             % ohm, Rbat + Rpri + Rsense + Ron
cal.tDwellMin = 0.2e-3;          % s, blanking: ignore switch-off before this
cal.tDwellMax = 6e-3;            % s, timeout
cal.VbatMin  = 6.0;              % V, under-voltage lockout
cal.Tdelay   = 1.5*cal.Ts;       % s, task + ADC delay for compensation (Unit Delay + ADC/task latency; = 15 us at Ts = 10 us)
cal.adcBits  = 10;
cal.IfsADC   = 12;               % A full scale of current channel
cal.VfsADC   = 20;               % V full scale of battery channel
cal.MfsADC   = 120;              % kPa full scale of the MAP channel
cal.rpmTab   = [1000 3000 6000 9000];
cal.advTab   = [10   20   30   35];   % deg before TDC (v1 table, used when no MAP is supplied)

% ---- v2: engine-derived tables (RTR 160 4V model; rows = MAP kPa, columns = rpm) ----
cal.useEngineMaps = true;        % false = force the v1 1-D table and fixed current target
cal.useAngleSched = true;        % false = force time-based scheduling even if trig is supplied
cal.rpmTab2 = 1000:1000:10000;
cal.mapTab  = 20:10:100;
% Spark advance, deg BTDC = min(best-torque, knock limit at KI 0.85), clipped 5..45 (engine simulation)
cal.advMap = [ ...
         27.0  36.0  40.1  43.1  44.9  45.0  45.0  45.0  45.0  45.0;
         26.9  34.0  38.4  40.8  43.2  44.1  44.8  45.0  45.0  45.0;
         25.7  32.0  36.4  38.7  41.4  42.1  43.6  44.7  44.9  45.0;
         23.3  29.9  34.4  36.7  39.3  39.7  41.2  42.8  44.1  44.6;
         21.0  27.9  32.3  34.6  36.9  37.6  38.6  40.2  41.9  42.5;
         18.8  26.0  30.2  32.5  34.6  36.2  36.5  37.9  39.2  40.4;
         16.2  24.5  28.3  30.9  32.5  35.3  35.1  36.2  37.5  38.9;
         11.4  22.8  26.9  29.9  30.6  34.3  34.2  35.0  36.3  37.7;
          9.1  21.8  26.0  29.4  29.9  33.7  34.0  34.8  36.1  37.5
        ];
% Required breakdown voltage, kV (new 0.7 mm gap, 25 C, Paschen at the spark instant)
cal.VbdMap = [ ...
          5.2   3.1   2.9   2.9   2.4   2.6   3.0   3.1   3.0   3.1;
          5.2   4.5   4.1   4.1   3.5   3.7   4.1   4.3   4.2   4.3;
          6.6   5.9   5.4   5.4   4.6   4.9   5.4   5.5   5.4   5.5;
          8.4   7.4   6.8   6.8   5.9   6.2   6.8   7.0   6.7   6.8;
         10.3   9.0   8.3   8.2   7.2   7.6   8.4   8.5   8.1   8.1;
         12.4  10.8   9.9   9.8   8.8   9.0  10.0  10.2   9.7   9.7;
         14.7  12.6  11.9  11.6  10.5  10.6  11.7  12.0  11.4  11.0;
         18.3  15.0  14.0  13.6  12.8  12.6  13.5  13.6  13.1  11.8;
         19.9  16.3  15.3  14.8  14.3  13.8  14.0  14.0  13.1  11.8
        ];
cal.kMargin = 1.5;               % -, margin on Vreq (cold -20 C + worn 1.0 mm gap = 1.55x in the engine model)
cal.Vavail  = 30e3;              % V, ASSUMED secondary voltage delivered at Itgt (6.2 A): set from your circuit
cal.ItgtMin = 5.2;               % A, minimum target. Simulated spark: 4.0 A gave 10.8 mJ / 0.74 ms, 6.2 A gave 41 mJ / 1.43 ms, so about 5.2 A is
                                 % needed to keep the project spark spec (>= 20 mJ, >= 1 ms) at every load. Re-check after Test 17 gives Vavail.
cal.mapDefault = 100;            % kPa, not used unless you wire it; no MAP input = v1 behaviour

% ---- v2: crank-wheel decoding and angle scheduling ----
cal.toothDeg   = 6;              % deg per tooth (60-2 wheel)
cal.gapRatio   = 2.5;            % -, period ratio that identifies the missing-tooth gap (nominal 3)
cal.trigOffsetDeg = 0;           % deg, angle of the first tooth after the gap, after TDC
cal.camSampleTooth = 10;         % tooth index at which the cam level is sampled
cal.camStuckRevs = 4;           % same cam level this many revolutions in a row = cam stuck / lost: fire every TDC and go to limp-home
cal.ectTab = [-20 0 20 40 60 80 100 120];   % degC            (ASSUMED trims - calibrate)
cal.ectAdv = [  4 4  3  2  1  0  -1  -3];   % deg advance added
cal.iatTab = [0 20 40 60 80];               % degC
cal.iatAdv = [0  0  0 -1 -3];               % deg advance added (hot intake air: retard)
% ---- advanced ECU tables (ASSUMED values - calibrate; cal.useAdvTables = false restores the previous behaviour) ----
cal.useAdvTables = true;
cal.ectMapBp  = [20 60 100];                       % kPa  rows of the ECT x load trim
cal.ectMapAdv = [0.5; 0.75; 1.0]*cal.ectAdv;       % deg  ECT trim scaled by load: 50 / 75 / 100 % of the 1-D trim (columns = cal.ectTab)
cal.idleEctTab = [-20 20 60 80];   cal.idleRpmTab = [2200 1800 1600 1450];   % idle speed target vs ECT [rpm] (warm = cal.idleRpm)
cal.crankEctTab = [-20 20 60 80];  cal.crankAdvOff = [4 2 1 0];              % cranking advance added vs ECT [deg] (warm = 0)
cal.tipTs = 0.02;  cal.tipDecay = 0.9;                                       % tip-in: rate sample period [s], retard decay per sample
cal.tipTab = [0 50 100 200 400];   cal.tipRetTab = [0 0 1 2 3];              % dTPS/dt [%/s] -> retard [deg]
cal.tipLrnUp = 0.1;  cal.tipLrnDn = 0.01;  cal.tipGainMin = 0.25;  cal.tipGainMax = 2.5;   % tip-in gain learning (retard = table * gain, so 0.75 .. 7.5 deg)
cal.knockPersist = false;  cal.knockFile = 'ign_knock_map.mat';  cal.knockSaveT = 2;       % keep the learned knock map + tip-in gain between runs (file in the current folder)
try, if evalin('base', 'exist(''ign_knock_persist'',''var'')'), cal.knockPersist = logical(evalin('base', 'ign_knock_persist')); end, catch, end
cal.mlPersist = cal.knockPersist;  cal.mlFile = 'ign_ml_map.mat';  cal.mlSaveT = 5;       % keep the learned healthy-MAP table between runs (same switch as the knock map)
try                                                % tuned settings from ml_evaluate: ml_cal_override (struct) in the base workspace overrides any cal field
    if evalin('base', 'exist(''ml_cal_override'',''var'')')
        ov = evalin('base', 'ml_cal_override');  fo = fieldnames(ov);
        for k = 1:numel(fo), cal.(fo{k}) = ov.(fo{k}); end
    end
catch
end
cal.knockSig = sum(cal.advMap(:));                 % file is ignored if the spark map changed since it was learned
cal.knockLrnStep = 0.5;  cal.knockLrnMax = 6;  cal.knockLrnRec = 0.02;       % learned knock map: step / max / recovery per revolution [deg]
% ML sensor monitor (see mlMonitor): advisory unless mlAct = true
cal.mlOn = true;  cal.mlAct = false;  cal.mlLog = true;
cal.mlTs = 0.02;  cal.mlMinRpm = 500;  cal.mlRpmMax = 12000;  cal.mlNR = 8;  cal.mlNT = 8;   % sample period [s], bin grid rpm x TPS
cal.mlNMin = 15;  cal.mlAlpha = 0.05;  cal.mlZ = 5;  cal.mlSigMin = 2;                       % samples before a bin is trusted, learn rate, z-threshold, sigma floor [kPa]
cal.mlUsePrior = true;  cal.mlPamb = 101.3;  cal.mlBand = 8;                                   % engine steady-state MAP map (pl_rpm, pl_throttle, pl_MAP_ratio): use it, ambient [kPa], allowed steady-state error [kPa]
cal.mlSteadyN = 25;  cal.mlPriorN = 10;  cal.mlSteadyM = 1.5;  cal.mlSteadyT = 2;  cal.mlSteadyR = 300;               % 'steady' = MAP, TPS, rpm spread over the last mlSteadyN samples below these
cal.mlFrozen = 0.05;  cal.mlFrozenMove = 5;                                                   % frozen MAP: spread below [kPa] over mlSteadyN samples while TPS moved more than [%]
cal.mlJump = 0.10;  cal.mlAttrT = 3;                                                           % sensor jump (fraction of range per sample) and how long it stays attributable [s]
cal.mlNoiseK = 3;  cal.mlNoiseMax = 6;  cal.mlNoiseWarm = 50;                                  % noise threshold = K * the sensor's own quietest level, clamped to mlNoiseThr..mlNoiseMax
cal.mlNoiseA = 0.1;  cal.mlNoiseThr = 2;                                                       % noise estimate smoothing, noisy-sensor threshold [kPa]
cal.mlHold = 10;  cal.mlClear = 25;                                                           % consecutive samples to set / clear the flag
cal.tpsIdle = 3;  cal.idleMaxRpm = 2500;  cal.idleRpm = 1450;  cal.kIdle = 0.004;  cal.idleAdvMax = 5;   % idle spark control
cal.crankRpm = 400;  cal.crankAdv = 5;      % cranking advance [deg BTDC] below this speed
cal.knockThr   = 0.5;            % knock sensor level above which a knock event is declared
cal.knockStep  = 2.0;            % deg retard per knocking revolution
cal.knockRec   = 0.25;           % deg recovered per quiet revolution
cal.knockMax   = 10;             % deg maximum retard
cal.missHold   = 0.3;            % s after start before misfires are counted
cal.missLimit  = 5;              % net misfire count that triggers limp-home
cal.limpExit   = 50;             % consecutive good firing revolutions to leave limp-home
cal.syncLossT  = 0.5;            % s without crank sync that triggers limp-home
cal.limpAdv    = 8;              % deg BTDC safe advance in limp-home
cal.limpRpm    = 6000;           % rev limit in limp-home
cal.rpmCut     = 10800;          % rev limiter (spark cut)
cal.advFloor   = -5;             % deg, lowest allowed advance after knock retard
cal.edgeJitter = 0;              % s peak-peak timing jitter on tooth edges (robustness test hook)
cal.glitchFrac = 0.5;           % edge closer than this fraction of the tooth period is rejected as noise
cal.missRatio  = 1.5;            % period ratio that identifies a single missing tooth (nominal 2)
cal.dbgSync    = false;          % test hook: publish decoder state in appdata 'ign_sync'
cal.trigTimeout = 0.1;           % s without a tooth edge = crank signal lost
cal.nAvg       = 8;              % teeth averaged for the speed estimate
cal.thMinStart = 6;              % deg, earliest charge start after the TDC reference

% ---- v2: dwell look-up table  dwell [ms] = f(current target, battery voltage)  ----
% Rows = primary current at switch-off (A), columns = Vbat (V). Default = RL model of your primary (Ltot, Rtot above),
% -(L/R)*ln(1 - I*R/Vb); cells beyond 0.95*Vb/R are penalised (not deliverable). OVERWRITE with bench data if you have it.
cal.useDwellTable = true;        % false = v1 RL formula for the dwell
cal.dwVb = [6 7 8 9 10 11 12 13 14 15 16];
cal.dwI  = [3 3.5 4 4.5 5 5.5 6 6.5 7 7.5 8];
cal.dwTab = [ ...
         2.398  1.994  1.707  1.492  1.326  1.193  1.084  0.994  0.917  0.852  0.795;
         2.906  2.398  2.043  1.780  1.577  1.416  1.285  1.176  1.084  1.006  0.938;
         3.459  2.831  2.398  2.081  1.839  1.647  1.492  1.364  1.256  1.164  1.084;
         4.067  3.296  2.775  2.398  2.112  1.888  1.707  1.557  1.432  1.326  1.234;
         4.740  3.799  3.177  2.732  2.398  2.138  1.929  1.757  1.614  1.492  1.388;
         5.494  4.346  3.606  3.085  2.698  2.398  2.159  1.964  1.801  1.663  1.545;
         6.353  4.946  4.067  3.459  3.013  2.670  2.398  2.177  1.994  1.839  1.707;
         7.351  5.610  4.564  3.858  3.345  2.955  2.647  2.398  2.193  2.020  1.872;
         8.539  6.353  5.105  4.283  3.695  3.253  2.906  2.628  2.398  2.206  2.043;
        10.009  7.198  5.698  4.740  4.067  3.565  3.177  2.866  2.611  2.398  2.218;
        11.937  8.175  6.353  5.232  4.462  3.895  3.459  3.113  2.831  2.597  2.398
        ];
cal.kLearn  = 0.4;               % -, learning gain of the dwell trim
cal.trimMax = 1.0e-3;            % s, limit of the learned trim

% ---- test hooks (inactive in normal use) ----
cal.sGain = 1;  cal.sOff = 0;  cal.sNoise = 0;  cal.sStuck = 0;   % current-sense fault injection
h = getappdata(0, 'ign_test');            % set by run_all_tests.m before each run

% ---- scan the circuit for plant values (Ltot, Rtot); fall back to the defaults above ----
cal.scanHW = true;
if isstruct(h) && isfield(h, 'scanHW'), cal.scanHW = h.scanHW; end
if cal.scanHW
    try
        sc = hwScan();
        g = fieldnames(sc);
        for i = 1:numel(g), cal.(g{i}) = sc.(g{i}); end
    catch
    end
end

if isstruct(h)
    f = fieldnames(h);
    for i = 1:numel(f), cal.(f{i}) = h.(f{i}); end
end
end

%% ============================================================================================================
%%  [L0] HARDWARE ABSTRACTION
%% ============================================================================================================
function s = hwScan(mdl)
%HWSCAN  @brief Read the plant values the controller needs from the Simulink circuit.
%  Returns a struct with only the fields it could find (s.Ltot, s.Rtot).
if nargin < 1 || isempty(mdl)
    try, mdl = bdroot; catch, mdl = 'ign_circuit'; end
end
if isempty(mdl), mdl = 'ign_circuit'; end

coil  = [mdl '/Nonlinear Transformer'];   % parameters: L, Leq, Req
rbat  = [mdl '/Resistor2'];               % parameter:  R
RsenseDefault = 0.01;
RonDefault    = 0.01;

s = struct();
try, load_system(mdl); catch, return; end

Lm  = hwNum(coil, 'L');
Leq = hwNum(coil, 'Leq');
if isfinite(Lm) && Lm > 0
    if ~isfinite(Leq) || Leq < 0, Leq = 0; end
    s.Ltot = Lm + Leq;
end

Rpri = hwNum(coil, 'Req');
Rbat = hwNum(rbat, 'R');
if isfinite(Rpri) && isfinite(Rbat)
    Rs = RsenseDefault;  Ron = RonDefault;
    try
        b = find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'RegExp','on', 'Name','(?i)(sense|shunt)');
        for q = 1:numel(b)
            v = hwNum(b{q}, 'R');
            if isfinite(v) && v > 0 && v < 1, Rs = v; break, end
        end
    catch
    end
    try
        b = find_system(mdl, 'LookUnderMasks','all', 'FollowLinks','on', 'RegExp','on', 'Ron','.');
        for q = 1:numel(b)
            v = hwNum(b{q}, 'Ron');
            if isfinite(v) && v > 0 && v < 1, Ron = v; break, end
        end
    catch
    end
    s.Rtot = Rbat + Rpri + Rs + Ron;
end
end

function v = hwNum(blk, param)
v = NaN;
try
    t = get_param(blk, param);
    v = str2double(t);
    if isnan(v)
        try, v = double(slResolve(t, blk)); catch, v = double(evalin('base', t)); end
    end
    if ~isscalar(v), v = NaN; end
catch
end
end

function y = adcQuant(x, fs, bits)
%ADCQUANT  @param x input [unit], fs full scale, bits resolution; @return y quantised value.
% ideal ADC: clip to [0, fs], round to nearest LSB
n  = 2^bits - 1;
xc = min(max(x, 0), fs);
y  = round(xc/fs*n)*fs/n;
end

%% ============================================================================================================
%%  [L4] DIAGNOSTICS: MAP SENSOR ML MONITOR, PERSISTENCE (NVM) AND OFFLINE REPLAY
%% ============================================================================================================
function ml = mlInit(cal)
ml = struct('mu', zeros(cal.mlNR, cal.mlNT), 'var', 4*ones(cal.mlNR, cal.mlNT), 'cnt', zeros(cal.mlNR, cal.mlNT), ...
            'bad', 0, 'good', 0, 'flag', false, 'tNext', 0, 'pred', NaN, 'nFlag', 0, ...
            'p1', NaN, 'p2', NaN, 'ms', 0, 'nzc', 0, 'noisy', false, 'sn0', Inf, 'nS', 0, ...
            'nl', 0, 'nlSaved', 0, 'tSave', 0, ...
            'pM', NaN, 'pT', NaN, 'tJM', -Inf, 'tJT', -Inf, 'who', 0, ...
            'bM', nan(1, cal.mlSteadyN), 'bT', nan(1, cal.mlSteadyN), 'bR', nan(1, cal.mlSteadyN), 'pErr', NaN, ...
            'pr', mlPrior(cal));
end

function pr = mlPrior(cal)
%MLPRIOR  Engine steady-state MAP map from the Engine_model.m part-load export (pl_rpm, pl_throttle, pl_MAP_ratio).
pr = struct('ok', false, 'r', [], 'th', [], 'M', [], 'sig', 0);
try
    if ~cal.mlUsePrior, return; end
    a = double(evalin('base', 'pl_rpm'));  b = double(evalin('base', 'pl_throttle'));  c = double(evalin('base', 'pl_MAP_ratio'));
    a = a(:);  b = b(:);  c = c(:);
    r = unique(a);  th = unique(b);
    if max(th) <= 1.5, thP = th*100; else, thP = th; end            % throttle fraction -> TPS [%]
    M = nan(numel(th), numel(r));
    [~, ir] = ismember(a, r);  [~, it] = ismember(b, th);
    M(sub2ind(size(M), it, ir)) = c*cal.mlPamb;
    if numel(r) < 2 || numel(th) < 2 || any(isnan(M(:))), return; end
    pr = struct('ok', true, 'r', r(:)', 'th', thP(:)', 'M', M, 'sig', sum(M(:)) + numel(M));
catch
end
end

function m = mlPriorMap(pr, rpm, tps)
m = interp2(pr.r, pr.th, pr.M, min(max(rpm, pr.r(1)), pr.r(end)), min(max(tps, pr.th(1)), pr.th(end)));
end

function tp = mlPriorTps(pr, rpm, mapMeas)
%MLPRIORTPS  TPS that the engine map says belongs to this rpm and MAP (inverse of the steady-state map).
tp = NaN;
try
    col = interp2(pr.r, pr.th, pr.M, min(max(rpm, pr.r(1)), pr.r(end))*ones(size(pr.th)), pr.th);
    [cs, k] = sort(col(:));  thk = pr.th(:);  thk = thk(k);
    [cs, iu] = unique(cs);   thk = thk(iu);
    if numel(cs) >= 2, tp = min(max(interp1(cs, thk, mapMeas, 'linear', 'extrap'), 0), 100); end
catch
end
end

function [ml, mapPred, flag] = mlMonitor(ml, t, rpm, tps, mapMeas, cal)
%MLMONITOR  MAP sensor monitor. Learns MAP per (rpm, TPS) bin while healthy (mean + variance), and checks MAP
%  - against what it learned (z-score, mlHold samples in a row),
%  - against the engine's steady-state MAP map when rpm, TPS and MAP are steady (catches a fault present from the start
%    and keeps faulty data out of the learned table),
%  - for noise (second difference, threshold = mlNoiseK x the sensor's own quietest level).
%  When the flag is set the fault is attributed (ml.who): 1 = MAP, 2 = TPS, 3 = unresolved. The sensor that JUMPED
%  (more than mlJump of its range in one sample while the other stayed put) in the last mlAttrT seconds is the suspect;
%  a MAP reading that stays exactly constant while TPS moves is a stuck MAP sensor (1);
%  a slow drift, a stuck TPS or a fault present from the start cannot be attributed (3). mapPred = learned bin value, or the engine map.
mapPred = NaN;  flag = ml.flag || ml.noisy;
if t < ml.tNext                                         % between feature samples
    if flag, mapPred = ml.pred; end
    return
end
ml.tNext = t + cal.mlTs;
if isnan(rpm) || rpm < cal.mlMinRpm, return; end

% ---- steadiness of the INPUTS (TPS, rpm) over the last mlSteadyN samples; MAP itself is not used so that MAP noise cannot hide it ----
ml.bM = [ml.bM(2:end) mapMeas];  ml.bT = [ml.bT(2:end) tps];  ml.bR = [ml.bR(2:end) rpm];
steadyIn = ~any(isnan(ml.bT)) && (max(ml.bT) - min(ml.bT)) < cal.mlSteadyT && (max(ml.bR) - min(ml.bR)) < cal.mlSteadyR;

% ---- noise: second difference removes steady values and ramps, leaves sensor noise: var(d2) = 6 sigma^2.
%      Only judged while TPS and rpm are steady: the engine's per-cycle MAP changes in steps during a throttle transient
%      and those steps are not sensor noise. ----
if ~isnan(ml.p2) && steadyIn
    d2 = mapMeas - 2*ml.p1 + ml.p2;
    ml.ms = (1 - cal.mlNoiseA)*ml.ms + cal.mlNoiseA*d2*d2/6;
    sn = sqrt(ml.ms);  ml.nS = ml.nS + 1;
    if ml.nS > cal.mlNoiseWarm && ~ml.noisy, ml.sn0 = min(ml.sn0, sn); end        % the sensor's own healthy noise floor
    if isinf(ml.sn0), thr = cal.mlNoiseThr; else, thr = min(max(cal.mlNoiseK*ml.sn0, cal.mlNoiseThr), cal.mlNoiseMax); end
    if ml.noisy
        ml.noisy = sn > 0.6*thr;
    else
        if sn > thr, ml.nzc = ml.nzc + 1; else, ml.nzc = 0; end
        ml.noisy = ml.nzc >= cal.mlHold;
    end
end
ml.p2 = ml.p1;  ml.p1 = mapMeas;

% ---- jumps (for attribution) ----
if ~isnan(ml.pM)
    dM = abs(mapMeas - ml.pM)/100;  dT = abs(tps - ml.pT)/100;
    if dM >= cal.mlJump && dT < cal.mlJump/3, ml.tJM = t; end
    if dT >= cal.mlJump && dM < cal.mlJump/3, ml.tJT = t; end
end
ml.pM = mapMeas;  ml.pT = tps;

% ---- steady-state detection and the engine prior ----
kp = numel(ml.bM) - cal.mlPriorN + 1;                          % engine-map check uses a shorter window than the noise check
steady = ~any(isnan(ml.bM(kp:end))) && (max(ml.bM(kp:end)) - min(ml.bM(kp:end))) < cal.mlSteadyM ...
         && (max(ml.bT(kp:end)) - min(ml.bT(kp:end))) < cal.mlSteadyT && (max(ml.bR(kp:end)) - min(ml.bR(kp:end))) < cal.mlSteadyR;
pv = false;  pe = NaN;  mP = NaN;
if ml.pr.ok
    mP = mlPriorMap(ml.pr, rpm, tps);
    if steady, pe = mapMeas - mP;  pv = abs(pe) > cal.mlBand;  ml.pErr = pe; end
end

% ---- learned bin ----
i = min(max(floor(rpm/cal.mlRpmMax*cal.mlNR) + 1, 1), cal.mlNR);
j = min(max(floor(tps/100*cal.mlNT) + 1, 1), cal.mlNT);
c   = ml.cnt(i,j);
sig = max(sqrt(ml.var(i,j)), cal.mlSigMin);
ml.pred = NaN;  z = NaN;  decide = false;  viol = false;  calm = false;
if c >= cal.mlNMin
    ml.pred = ml.mu(i,j);
    z = abs(mapMeas - ml.mu(i,j))/sig;
    if steady, decide = true;  viol = z > cal.mlZ;  calm = z < 0.5*cal.mlZ; end    % judged only in steady state: MAP is still settling after a throttle move
end
if steady && ml.pr.ok
    if c < cal.mlNMin
        decide = true;  viol = pv;  calm = abs(pe) < 0.5*cal.mlBand;
    else
        viol = viol || pv;  calm = calm && ~pv;
    end
end
if isnan(ml.pred) && ml.pr.ok, ml.pred = mP; end         % no learned value yet: the engine's steady-state map

if decide
    if viol
        ml.bad = ml.bad + 1;  ml.good = 0;
    elseif calm
        ml.bad = 0;  ml.good = ml.good + 1;
    else
        ml.bad = 0;  ml.good = 0;
    end
    if ~ml.flag && ml.bad >= cal.mlHold
        ml.flag = true;  ml.nFlag = ml.nFlag + 1;
        rM = max(ml.bM) - min(ml.bM);  rT = max(ml.bT) - min(ml.bT);
        if rM < cal.mlFrozen && rT > cal.mlFrozenMove,          ml.who = 1;      % MAP frozen while TPS moved: stuck MAP sensor
        elseif ml.tJM > ml.tJT && (t - ml.tJM) <= cal.mlAttrT,  ml.who = 1;
        elseif ml.tJT > ml.tJM && (t - ml.tJT) <= cal.mlAttrT,  ml.who = 2;
        else,                                                    ml.who = 3; end
    end
    if ml.flag && ml.good >= cal.mlClear, ml.flag = false;  ml.who = 0; end
end

% ---- learn only while the sensor looks healthy, agrees with the engine map, and everything is steady ----
if ~ml.flag && ~ml.noisy && ~pv && steady                % steady-state values only: the table holds settled MAP, not transients
    if c == 0
        ml.mu(i,j) = mapMeas;
    else
        d = mapMeas - ml.mu(i,j);
        if c < cal.mlNMin || abs(d)/sig <= cal.mlZ
            ml.mu(i,j)  = ml.mu(i,j) + cal.mlAlpha*d;
            ml.var(i,j) = (1 - cal.mlAlpha)*ml.var(i,j) + cal.mlAlpha*d*d;
        end
    end
    ml.cnt(i,j) = c + 1;  ml.nl = ml.nl + 1;
end
flag = ml.flag || ml.noisy;
if flag, mapPred = ml.pred; end
if cal.mlLog
    setappdata(0, 'ign_ml', struct('t', t, 'flag', ml.flag, 'noisy', ml.noisy, 'who', ml.who, 'z', z, 'priorErr', ml.pErr, ...
        'sigNoise', sqrt(ml.ms), 'sigNoise0', ml.sn0, 'pred', ml.pred, 'meas', mapMeas, 'nFlag', ml.nFlag));
end
end

function [K, g] = knockLoad(cal, K, g)
try
    if isfile(cal.knockFile)
        S = load(cal.knockFile);
        if isfield(S, 'sig') && abs(S.sig - cal.knockSig) < 1e-9 && isequal(size(S.K), size(K)), K = S.K;  g = S.g; end
    end
catch
end
end

function knockSave(cal, K, g)
try
    sig = cal.knockSig;  %#ok<NASGU>
    save(cal.knockFile, 'K', 'g', 'sig');
catch
end
end

function ml = mlLoad(cal, ml)
% needs the engine prior: its checksum ties the file to the engine data it was learned with (engine changed -> file ignored)
try
    if ml.pr.ok && isfile(cal.mlFile)
        S = load(cal.mlFile);
        if isfield(S, 'psig') && abs(S.psig - ml.pr.sig) < 1e-9 && isequal(size(S.mu), size(ml.mu)) && S.rpmMax == cal.mlRpmMax
            ml.mu = S.mu;  ml.var = S.var;  ml.cnt = S.cnt;
            if isfield(S, 'sn0'), ml.sn0 = S.sn0; end
        end
    end
catch
end
end

function mlSave(cal, ml)
try
    mu = ml.mu;  var = ml.var;  cnt = ml.cnt;  rpmMax = cal.mlRpmMax;  psig = ml.pr.sig;  sn0 = ml.sn0;  %#ok<NASGU>
    save(cal.mlFile, 'mu', 'var', 'cnt', 'rpmMax', 'psig', 'sn0');
catch
end
end

function R = mlReplay(S)
%MLREPLAY  Offline run of the MAP monitor. S: t, rpm, tps, map (column vectors), optional cal (struct of overrides).
cal = ign_cal();
if isfield(S, 'cal'), f = fieldnames(S.cal);  for k = 1:numel(f), cal.(f{k}) = S.cal.(f{k}); end, end
cal.mlOn = true;  cal.mlLog = false;  cal.mlPersist = false;  cal.mlTs = 0;      % mlTs = 0: use every supplied sample
ml = mlInit(cal);
n = numel(S.t);  flag = false(n,1);  noisy = false(n,1);  who = zeros(n,1);  pErrMax = 0;  snMax = 0;  zMax = 0;
for k = 1:n
    [ml, ~, ~] = mlMonitor(ml, S.t(k), S.rpm(k), S.tps(k), S.map(k), cal);
    flag(k) = ml.flag;  noisy(k) = ml.noisy;  who(k) = ml.who;
    pErrMax = max([pErrMax, abs(ml.pErr)]);  snMax = max(snMax, sqrt(ml.ms));          % max ignores NaN
end
R = struct('flag', flag, 'noisy', noisy, 'who', who, 'priorOK', ml.pr.ok, 'priorErr', ml.pErr, 'priorErrMax', pErrMax, 'sigNoiseMax', snMax);
end