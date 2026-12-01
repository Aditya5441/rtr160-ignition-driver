%% 
%% rtr160_main.m  -  TVS Apache RTR 160 4V engine, crank-angle resolved model (MATLAB)
% Single-cylinder, 4-stroke, SI, 4-valve SOHC, port fuel injection.
% Run this file (MATLAB R2016b or newer: a script with local functions at the end).
%
% Models (every 0.5 deg, 720 deg per cycle): slider-crank, throttle + air box, intake runner inertance,
% intake/exhaust valves, single-zone cylinder with unburned/burned gas, Wiebe combustion, Woschni heat
% transfer, knock (Livengood-Wu) with ECU retard, exhaust header inertance + tail pipe, friction,
% reciprocating inertia, free-running crank speed with a 60-2 wheel, Paschen breakdown voltage at the spark.
%
% Spark timing comes from a calibrated MBT/knock-limited map (cal_spark_table).
% Calibrated ONLY to the two published points: 14.73 Nm @ 7500 rpm and 17.55 PS @ 9250 rpm.
% Valve timing, lifts, rod length, volumes, wall temperatures are assumptions (see build_engine).
% Direct port of rtr160_engine.py. Units: SI unless named deg/rpm/bar. Crank angle 0 = firing TDC.
%
% Switches --------------------------------------------------------------------------------------
DO_PART_LOAD = true;     % rpm x throttle map (slower)
DO_SPARK_SWEEP = true;
DO_VBD_MAP = true;
DO_TRANSIENT = true;
DO_DYNAMIC = true;       % cold start / idle / warm-up and tip-in with fuel wall wetting
DO_MAPS = true;          % MAP x rpm lookup tables (calibration-style)
DO_EXPORT = true;        % put EVERY output into the MATLAB workspace as variables (see section 8)
OP_RPM = 3000;           % operating point exported as op_* (scalars) and ca_* (crank-angle vectors)
OP_THR = 0.15;           %   throttle 0..1 (1 = wide open)
E = build_engine();
fprintf('RTR 160 4V: %.2f cc, Vc %.2f cc, CR %.1f\n', E.Vd*1e6, E.Vc*1e6, E.s.CR);
if ~exist('rtr160_results','dir'), mkdir('rtr160_results'); end
tic;

%% 1. Full-load curve ---------------------------------------------------------------------------
rpms = [1000:500:10500, 7500 9250]; rpms = unique(rpms);
WOT = [];
for r = rpms
    m = steady_point(E, r, 1.0, 40, 12, 11, true, true, [], []);
    WOT = [WOT; m]; %#ok<AGROW>
end
WOTt = struct2table(WOT);
writetable(WOTt, 'rtr160_results/wot_curve.csv');
fprintf('WOT curve done (%.0f s)\n', toc);
iT = find(WOTt.rpm==7500); iP = find(WOTt.rpm==9250);
fprintf('Torque @7500 = %.2f Nm (published 14.73) | Power @9250 = %.2f PS (published 17.55)\n', ...
    WOTt.torque_Nm(iT), WOTt.power_PS(iP));

%% 2. Crank-angle resolved cases ------------------------------------------------------------------
cases = {'wot_3000rpm',3000,1.0; 'wot_7500rpm',7500,1.0; 'wot_9250rpm',9250,1.0; ...
         'part_3000rpm_thr15pct',3000,0.15; 'closed_throttle_2000rpm',2000,0.0};
CA = struct();
for i = 1:size(cases,1)
    [mm, ~, ~, E] = steady_point(E, cases{i,2}, cases{i,3}, 40, 2, 1, true, false, [], []); %#ok<ASGLU>
    T = crank_table(E);
    CA.(cases{i,1}) = T;
    writetable(T, ['rtr160_results/cycle_' cases{i,1} '.csv']);
end
fprintf('crank-angle tables done\n');

%% 3. Part-load map -------------------------------------------------------------------------------
if DO_PART_LOAD
    mr = 1000:1000:10000; mu = [0 0.03 0.05 0.07 0.10 0.15 0.20 0.30 0.50 1.0];
    PM = [];
    for r = mr
        for u = mu
            PM = [PM; steady_point(E, r, u, 30, 6, 21, true, true, [], [])]; %#ok<AGROW>
        end
    end
    writetable(struct2table(PM), 'rtr160_results/part_load_map.csv');
    fprintf('part-load map done (%.0f s)\n', toc);
end

%% 4. Spark sweep / MBT -----------------------------------------------------------------------------
if DO_SPARK_SWEEP
    advs = 6:3:54; SW = []; MBT = [];
    for r = 2000:2000:10000
        tq = zeros(size(advs)); ki = tq;
        for j = 1:numel(advs)
            m = steady_point(E, r, 1.0, 24, 3, 1, false, false, advs(j), []);
            tq(j) = m.torque_Nm; ki(j) = m.knock_integral;
            SW = [SW; struct('rpm', r, 'spark_adv_deg', advs(j), 'torque_Nm', m.torque_Nm, ...
                'MFB50_deg', m.MFB50_deg, 'p_max_bar', m.p_max_bar, 'knock_integral', m.knock_integral)]; %#ok<AGROW>
        end
        [~, i0] = max(tq); lo = max(i0-2,1); hi = min(i0+2,numel(advs));
        cf = polyfit(advs(lo:hi), tq(lo:hi), 2);
        if cf(1) < 0, mbt = -cf(2)/(2*cf(1)); else, mbt = advs(i0); end
        ok = find(ki <= 0.85); if isempty(ok), kl = advs(1); else, kl = advs(ok(end)); end
        MBT = [MBT; struct('rpm', r, 'MBT_deg', mbt, 'knock_limit_deg', kl, 'recommended_deg', min(mbt,kl), ...
            'ECU_table_deg', spark_advance(E, r, 0.95), 'peak_torque_Nm', max(tq))]; %#ok<AGROW>
    end
    writetable(struct2table(SW), 'rtr160_results/spark_sweep.csv');
    writetable(struct2table(MBT), 'rtr160_results/spark_mbt_map.csv');
    disp(struct2table(MBT));
    fprintf('spark sweep done (%.0f s)\n', toc);
end

%% 5. Breakdown voltage map (same format as eng.Vbd in run_all_tests.m) -----------------------------
if DO_VBD_MAP
    vb_rpm = 1000:1000:6000; vb_load = [0.35 0.6 0.8 1.0];
    VB = zeros(numel(vb_load), numel(vb_rpm));
    for j = 1:numel(vb_rpm)
        r = vb_rpm(j);
        f = @(u) steady_point(E, r, u, 26, 3, 1, false, false, [], []);
        m1 = f(1.0); m0 = f(0.0);
        for i = 1:numel(vb_load)
            L = vb_load(i);
            if L >= m1.MAP_ratio, m = m1;
            elseif m0.MAP_ratio >= L, m = m0;
            else
                u = fzero(@(x) getfield(f(x), 'MAP_ratio') - L, [0 1], optimset('TolX', 2e-3)); %#ok<GFLD>
                m = f(u);
            end
            VB(i,j) = m.Vbd_kV;
        end
    end
    eng.rpm = vb_rpm; eng.load = vb_load; eng.Vbd = 1e3*VB;  %#ok<STRNU>
    nom.Vbd = interp1(vb_rpm, VB(end,:), 3000)*1e3;       % V, 3000 rpm full load (as in run_all_tests.m)
    save('rtr160_results/eng_Vbd.mat', 'eng');
    fprintf('eng.Vbd [V] (rows = load %s, cols = rpm %s):\n', mat2str(vb_load), mat2str(vb_rpm)); disp(1e3*VB);
end

%% 6. Free-running transient: throttle step, speed ripple, 60-2 wheel, ECU rpm ------------------------
if DO_TRANSIENT
    ET = build_engine('J_engine', 0.075);
    [TS, CY, TEETH] = run_transient(ET, 3000, 1.0, 0.5, 3.2, 3.0, 1.5e-5);
    writetable(TS, 'rtr160_results/transient_time_series.csv');
    writetable(CY, 'rtr160_results/transient_cycles.csv');
    writetable(TEETH, 'rtr160_results/transient_teeth.csv');
    fprintf('transient done: %d cycles, final %.0f rpm\n', height(CY), CY.rpm_end(end));
end

%% 6b. Lookup tables on a MAP x rpm grid (rows = MAP kPa, columns = rpm) ------------------------------
if DO_MAPS
    RPMg = 1000:500:10500; MAPg = 20:10:100;
    THR = [0 .02 .03 .04 .05 .06 .08 .10 .13 .17 .22 .30 .40 .55 .75 1];
    names = {'torque_Nm','power_kW','BMEP_bar','BSFC_g_kWh','fuel_flow_g_s','air_flow_g_s','VE','lambda', ...
             'spark_adv_deg','EGT_K','p_max_bar','MFB50_deg','knock_integral','p_spark_bar','T_spark_K','Vbd_kV'};
    MAPS = struct();
    for q = 1:numel(names), MAPS.(names{q}) = zeros(numel(MAPg), numel(RPMg)); end
    for j = 1:numel(RPMg)
        S = [];
        for u = THR
            S = [S; steady_point(E, RPMg(j), u, 30, 3, 1, true, false, [], [])]; %#ok<AGROW>
        end
        mp = cummax([S.MAP_ratio]*E.pamb/1e3); [mp, iu] = unique(mp);
        mq = min(max(MAPg, mp(1)), mp(end));
        for q = 1:numel(names)
            v = [S.(names{q})]; v = v(iu);
            MAPS.(names{q})(:,j) = interp1(mp, v, mq, 'linear');
        end
    end
    MAPS.BSFC_g_kWh = min(MAPS.BSFC_g_kWh, 1500);
    save('rtr160_results/rtr160_maps_matlab.mat', 'MAPS', 'RPMg', 'MAPg');
    figure('Name','RTR160 maps','Color','w','Position',[60 60 1200 700]);
    sp = {'torque_Nm','BSFC_g_kWh','spark_adv_deg','Vbd_kV','VE','EGT_K'};
    for q = 1:6
        subplot(2,3,q); contourf(RPMg, MAPg, MAPS.(sp{q}), 16); colorbar; title(strrep(sp{q},'_','\_'));
        xlabel('rpm'); ylabel('MAP (kPa)');
    end
    saveas(gcf, 'rtr160_results/maps.png');
    fprintf('lookup tables done (%.0f s)\n', toc);
end

%% 6c. Cold start, idle control, warm-up and tip-in / tip-out with fuel wall wetting ----------------------
if DO_DYNAMIC
    idle = run_idle_warmup(360, 0);
    writetable(struct2table(idle), 'rtr160_results/idle_cold_start_warmup.csv');
    cases = {'hot_wet', 1.0, true; 'hot_dry', 1.0, false; 'cold_wet', 0.35, true};
    STEP = struct();
    for i = 1:size(cases,1)
        d = run_step(cases{i,2}, cases{i,3});
        STEP.(cases{i,1}) = d;
        writetable(struct2table(d), ['rtr160_results/step_' cases{i,1} '.csv']);
        ph = {d.phase}; tip = d(strcmp(ph,'tip-in')); tip = tip(1:min(12,numel(tip)));
        fprintf('step %-9s lambda tip-in min/max %.2f / %.2f\n', cases{i,1}, min([tip.lambda]), max([tip.lambda]));
    end
    last = idle([idle.time_s] > max([idle.time_s]) - 20);
    fprintf('idle after warm-up: %.0f rpm, lambda %.2f, FMEP %.2f bar\n', mean([last.rpm]), mean([last.lambda]), mean([last.FMEP_bar]));
    figure('Name','RTR160 dynamic','Color','w','Position',[70 70 1200 650]);
    subplot(2,3,1); plot([idle.time_s],[idle.rpm]); title('Cold start idle speed'); xlabel('s'); ylabel('rpm'); grid on
    subplot(2,3,2); plot([idle.time_s],[idle.lambda]); hold on; plot([idle.time_s],[idle.lambda_commanded],'--'); ylim([0.6 1.3]);
    title('Cold enrichment'); xlabel('s'); legend('actual','commanded'); grid on
    subplot(2,3,3); yyaxis left; plot([idle.time_s],[idle.FMEP_bar]); ylabel('FMEP (bar)'); yyaxis right; plot([idle.time_s],[idle.warm]);
    ylabel('warm-up state'); title('Oil friction and warm-up'); xlabel('s'); grid on
    fn = fieldnames(STEP);
    for i = 1:numel(fn)
        d = STEP.(fn{i});
        subplot(2,3,4); plot([d.time_s],[d.lambda]); hold on
        subplot(2,3,5); plot([d.time_s],[d.torque_Nm]); hold on
        subplot(2,3,6); plot([d.time_s],[d.MAP_ratio]*101.3); hold on
    end
    subplot(2,3,4); title('Throttle step 3000 rpm: lambda'); ylim([0.6 1.4]); legend(strrep(fn,'_',' ')); grid on; xlabel('s')
    subplot(2,3,5); title('Torque per cycle (Nm)'); grid on; xlabel('s')
    subplot(2,3,6); title('MAP (kPa)'); grid on; xlabel('s')
    saveas(gcf, 'rtr160_results/dynamic.png');
    fprintf('dynamic scenarios done (%.0f s)\n', toc);
end

%% 7. Plots -------------------------------------------------------------------------------------------
figure('Name','RTR160 full load','Color','w','Position',[50 50 1300 700]);
subplot(2,3,1); yyaxis left; plot(WOTt.rpm, WOTt.torque_Nm,'-'); hold on; plot(7500,14.73,'o','MarkerSize',10);
ylabel('torque (Nm)'); ylim([0 18]); yyaxis right; plot(WOTt.rpm, WOTt.power_PS,'-'); plot(9250,17.55,'s','MarkerSize',10);
ylabel('power (PS)'); ylim([0 22]); xlabel('rpm'); title('Full load vs published points'); grid on;
subplot(2,3,2); plot(WOTt.rpm, WOTt.BSFC_g_kWh); xlabel('rpm'); ylabel('BSFC (g/kWh)'); title('BSFC, full load'); grid on;
subplot(2,3,3); plot(WOTt.rpm, WOTt.VE); hold on; plot(WOTt.rpm, WOTt.p_max_bar/100); xlabel('rpm');
legend('VE','p_{max}/100 bar'); title('VE and peak pressure'); grid on;
T7 = CA.wot_7500rpm;
subplot(2,3,4); yyaxis left; plot(T7.theta_deg, T7.p_cyl_Pa/1e5); ylabel('p (bar)'); xlim([-120 140]);
yyaxis right; plot(T7.theta_deg, T7.xw_wiebe); ylabel('burn fraction'); xlabel('deg ATDC'); title('Combustion WOT 7500'); grid on;
subplot(2,3,5); plot(T7.theta_deg, T7.p_cyl_Pa/1e5,'k'); hold on; plot(T7.theta_deg, T7.p_intake_port_Pa/1e5);
plot(T7.theta_deg, T7.p_exhaust_port_Pa/1e5); ylim([0 3]); xlabel('deg'); ylabel('bar');
legend('cyl','intake port','exhaust port'); title('Gas exchange WOT 7500'); grid on;
subplot(2,3,6); loglog(T7.V_m3*1e6, T7.p_cyl_Pa/1e5); hold on;
loglog(CA.wot_3000rpm.V_m3*1e6, CA.wot_3000rpm.p_cyl_Pa/1e5); xlabel('V (cc)'); ylabel('p (bar)'); title('p-V'); grid on;
saveas(gcf, 'rtr160_results/overview.png');
if DO_TRANSIENT
    figure('Name','RTR160 transient','Color','w','Position',[80 80 1100 600]);
    subplot(2,2,1); plot(TS.time_s, TS.rpm_instant); hold on; plot(CY.time_s, CY.rpm,'.'); xlabel('s'); ylabel('rpm');
    title('Throttle step: speed with in-cycle ripple'); grid on;
    subplot(2,2,2); plot(TEETH.edge_time_s, TEETH.rpm_true); hold on; plot(TEETH.edge_time_s, TEETH.rpm_ecu_measured);
    legend('true','ECU from teeth'); xlabel('s'); ylabel('rpm'); title('60-2 wheel rpm measurement'); grid on;
    subplot(2,2,3); plot(CY.time_s, CY.torque_Nm); xlabel('s'); ylabel('Nm'); title('Brake torque per cycle'); grid on;
    subplot(2,2,4); plot(CY.time_s, CY.Vbd_kV); xlabel('s'); ylabel('kV'); title('Breakdown voltage per cycle'); grid on;
    saveas(gcf, 'rtr160_results/transient.png');
end

%% 8. Export every output to the MATLAB workspace (for the controller code and the Simulink ignition circuit) ----
% Variable families created (all in the base workspace, also saved to rtr160_results/rtr160_workspace.mat):
%   op_<name>     scalars of the operating point (OP_RPM, OP_THR): op_torque_Nm, op_Vbd_kV, op_p_spark_bar ...
%   ca_<name>     crank-angle vectors (1440 x 1, every 0.5 deg) of that operating point: ca_theta_deg, ca_p_cyl_Pa ...
%   wot_<name>    full-load curve vectors:  wot_rpm, wot_torque_Nm, wot_power_PS, wot_BSFC_g_kWh ...
%   pl_<name>     part-load map vectors (rpm x throttle list), if DO_PART_LOAD
%   map_<name>    MAP x rpm lookup matrices (rows = map_kPa_bp, cols = map_rpm_bp), if DO_MAPS
%   mbt_<name>, sweep_<name>   spark MBT / knock-limit and spark-sweep results
%   sig_<name>    within-cycle TIMESERIES objects from the throttle-step run: sig_rpm_instant, sig_p_cyl_bar ...
%   cyc_<name>    per-cycle TIMESERIES (zero-order hold): cyc_rpm, cyc_MAP_ratio, cyc_spark_adv_deg, cyc_Vbd_kV,
%                 cyc_p_spark_bar, cyc_T_spark_K, cyc_lambda, cyc_torque_Nm, cyc_EGT_K ...
%   trigger_60_2  TIMESERIES of the 60-2 crank-wheel pulse train;  ecu_rpm  TIMESERIES of the ECU's rpm from the teeth
%   cam_720, map_kPa   TIMESERIES: cam-phase level and manifold pressure (kPa) = the extra inputs of ign_ctrl v2
%   tooth_<name>  tooth tables (tooth_edge_time_s, tooth_rpm_true, tooth_rpm_ecu_measured ...)
%   eng, nom      structs in the format run_all_tests.m expects (eng.rpm, eng.load, eng.Vbd, nom.Vbd)
if DO_EXPORT
    exported = {};
    [op, ~, ~, Eop] = steady_point(E, OP_RPM, OP_THR, 40, 6, 1, true, true, [], []);
    exported = [exported, export_vars('op', op)];
    exported = [exported, export_vars('ca', crank_table(Eop))];
    exported = [exported, export_vars('wot', WOTt)];
    if exist('PM', 'var'), exported = [exported, export_vars('pl', struct2table(PM))]; end
    if exist('MAPS', 'var')
        exported = [exported, export_vars('map', MAPS)];
        assignin('base', 'map_rpm_bp', RPMg); assignin('base', 'map_kPa_bp', MAPg);
        exported = [exported, {'map_rpm_bp', 'map_kPa_bp'}];
    end
    if exist('MBT', 'var'), exported = [exported, export_vars('mbt', struct2table(MBT))]; end
    if exist('SW', 'var'), exported = [exported, export_vars('sweep', struct2table(SW))]; end
    if DO_TRANSIENT
        exported = [exported, export_ts('sig', TS.time_s, TS, false)];
        exported = [exported, export_ts('cyc', CY.time_s, CY, true)];
        exported = [exported, export_vars('tooth', TEETH)];
        te = TEETH.edge_time_s; w = 0.5./TEETH.rpm_true;          % tooth pulse = half a tooth period (3 deg)
        tt = [0; reshape([te.'; (te + w).'], [], 1)]; vv = [0; repmat([1; 0], numel(te), 1)];
        trigger_60_2 = setinterpmethod(timeseries(vv, tt, 'Name', 'trigger_60_2'), 'zoh'); %#ok<NASGU>
        ecu_rpm = setinterpmethod(timeseries(TEETH.rpm_ecu_measured, te, 'Name', 'ecu_rpm'), 'zoh'); %#ok<NASGU>
        assignin('base', 'trigger_60_2', trigger_60_2); assignin('base', 'ecu_rpm', ecu_rpm);
        % cam-phase level (1 during the 360 deg before the firing TDC) and MAP in kPa: extra inputs of ign_ctrl v2
        cam_720 = setinterpmethod(timeseries(double(mod(TS.crank_angle_abs_deg, 720) < 360), TS.time_s, 'Name', 'cam_720'), 'zoh'); %#ok<NASGU>
        map_kPa = setinterpmethod(timeseries(CY.MAP_ratio*E.pamb/1e3, CY.time_s, 'Name', 'map_kPa'), 'zoh'); %#ok<NASGU>
        assignin('base', 'cam_720', cam_720); assignin('base', 'map_kPa', map_kPa);
        exported = [exported, {'trigger_60_2', 'ecu_rpm', 'cam_720', 'map_kPa'}];
    end
    if DO_VBD_MAP, exported = [exported, {'eng', 'nom'}]; end
    exported = unique(exported);
    exported = exported(cellfun(@(n) evalin('base', ['exist(''' n ''',''var'')']) == 1, exported));
    save('rtr160_results/rtr160_workspace.mat', exported{:});
    writetable(table(exported(:), 'VariableNames', {'variable'}), 'rtr160_results/workspace_variables.csv');
    fprintf('Exported %d variables to the workspace (list: rtr160_results/workspace_variables.csv).\n', numel(exported));
    fprintf('Reload later without re-running:  load(''rtr160_results/rtr160_workspace.mat'')\n');
end

save('rtr160_results/rtr160_engine_data.mat', 'WOT', 'CA', 'E');
fprintf('ALL DONE (%.0f s). Results in rtr160_results/\n', toc);

%% ======================================================================================================
%%                                           LOCAL FUNCTIONS
%% ======================================================================================================

function E = build_engine(varargin)
    s = struct( ...
        'bore_mm',62.0, 'stroke_mm',52.9, 'CR',10.0, 'rod_mm',100.0, 'valves_int',2, 'valves_exh',2, ...
        'dv_int_mm',23.0, 'dv_exh_mm',20.0, 'lift_int_mm',8.9, 'lift_exh_mm',8.0, ...
        'IVO_deg',-378.0, 'IVC_deg',-128.0, 'EVO_deg',122.0, 'EVC_deg',380.0, 'lift_shape',1.6, ...
        'throttle_mm',32.0, 'A_bypass_mm2',0.3, 'V_intake_L',0.30, 'V_port_L',0.06, 'A_runner_mm2',650.0, ...
        'L_runner_mm',324.0, 'K_runner',0.6, 'V_xport_L',0.08, 'A_header_mm2',700.0, 'L_header_mm',413.0, ...
        'K_header',1.4, 'V_exhaust_L',1.50, 'A_tail_mm2',300.0, 'A_airbox_mm2',450.0, 'm_recip_kg',0.26, ...
        'J_engine',0.045, 'LHV',43.5e6, 'AFR_st',14.6, 'knock_tau_mult',2.2, 'port_flow_scale',1.205, 'RON',91.0, ...
        'eta_comb',0.977, 'k_ht',0.75, 'burn_dur_deg',67.7, 'wiebe_m',2.0, 'delay_deg',5.0, ...
        'T_wall_head_K',440.0, 'T_wall_piston_K',480.0, 'T_wall_liner_K',400.0, ...
        'FMEP_A',0.304, 'FMEP_B',0.0045, 'FMEP_C',0.0551, 'FMEP_D',0.0009, 'spark_gap_mm',0.70, ...
        'T_amb_K',298.15, 'altitude_m',0.0, 'T_intake_K',306.0, 'dth',0.5, ...
        'ccv_scale',3.0, 'use_cal_spark',true);
    for k = 1:2:numel(varargin), s.(varargin{k}) = varargin{k+1}; end
    E.s = s; E.R = 288.0;
    E.bore = s.bore_mm*1e-3; E.stroke = s.stroke_mm*1e-3; E.rod = s.rod_mm*1e-3;
    E.Ab = pi/4*E.bore^2; E.Vd = E.Ab*E.stroke; E.Vc = E.Vd/(s.CR-1);
    E.pamb = 101325*(1-2.25577e-5*s.altitude_m)^5.25588; E.Tamb = s.T_amb_K;
    E.rho_ref = E.pamb/(E.R*E.Tamb);
    th = (-360:s.dth:360-s.dth)'; thr = th*pi/180; r = E.stroke/2;
    root = sqrt(E.rod^2 - (r*sin(thr)).^2);
    x = r*(1-cos(thr)) + E.rod - root;
    [~, i0] = min(abs(th)); x = x - x(i0);
    dx = r*sin(thr).*(1 + r*cos(thr)./root);
    d2x = (circshift(dx,-1) - circshift(dx,1))/(2*s.dth*pi/180);
    E.th = th; E.x = x; E.dx = dx; E.d2x = d2x;
    E.V = E.Vc + E.Ab*x; E.dV = E.Ab*dx; E.Al = pi*E.bore*(E.Vc/E.Ab + x);
    E.lift_i = valve_lift(th, s.IVO_deg, s.IVC_deg, s.lift_int_mm*1e-3, s.lift_shape);
    E.lift_e = valve_lift(th, s.EVO_deg, s.EVC_deg, s.lift_exh_mm*1e-3, s.lift_shape);
    CFL = [0 0.05 0.10 0.15 0.20 0.25 0.30 0.40]; CFV = [0 0.19 0.37 0.52 0.60 0.62 0.63 0.63];
    di = s.dv_int_mm*1e-3; de = s.dv_exh_mm*1e-3;
    E.Ai = s.port_flow_scale*s.valves_int*interp1(CFL, CFV, min(E.lift_i/di, 0.4))*pi/4*di^2;
    E.Ae = 0.95*s.port_flow_scale*s.valves_exh*interp1(CFL, CFV, min(E.lift_e/de, 0.4))*pi/4*de^2;
    E.Ath_max = 0.85*pi/4*(s.throttle_mm*1e-3)^2; E.A_by = s.A_bypass_mm2*1e-6;
    E.Ah = 1.35*E.Ab; E.Ap = 1.05*E.Ab;
    % gas property tables (sensible energy referenced to 298 K)
    TG = (200:10:3600)'; Tk = [200 300 500 800 1000 1500 2000 2500 3000 3600];
    cvu = [0.713 0.718 0.744 0.812 0.854 0.923 0.961 0.983 0.995 1.005];
    cvb = [0.74 0.787 0.84 0.93 0.99 1.07 1.17 1.45 1.85 2.20];
    E.CVU = interp1(Tk, cvu, TG)*1000; E.CVB = interp1(Tk, cvb, TG)*1000;
    E.UU = cum_u(E.CVU, TG); E.UB = cum_u(E.CVB, TG);
    E.out = zeros(numel(th), 26); E.sc = zeros(1, 18);
    E.sp = cal_spark_table(); E.TG = TG;
end

function u = cum_u(cv, TG)
    u = [0; cumsum(0.5*(cv(2:end)+cv(1:end-1)).*diff(TG))];
    u = u - interp1(TG, u, 298.0);
end

function lift = valve_lift(th, th_open, th_close, lmax, k)
    d = mod(th - th_open, 720); dur = mod(th_close - th_open, 720);
    x = min(max(d/dur, 0), 1);
    lift = zeros(size(th)); in = d < dur;
    lift(in) = lmax*sin(pi*x(in)).^k;
end

function a = spark_advance(E, rpm, load)
    if E.s.use_cal_spark
        rq = min(max(rpm, E.sp.rpm(1)), E.sp.rpm(end));
        mq = min(max(load*E.pamb/1e3, E.sp.map(1)), E.sp.map(end));
        a = interp2(E.sp.rpm, E.sp.map, E.sp.tab, rq, mq, 'linear'); return;
    end
    % ign_ctrl.m table (full load) + part-load add-on
    base = interp1([1000 3000 6000 9000], [10 20 30 35], rpm, 'linear', 'extrap');
    base = min(max(base, 10), 35);
    part = 12*max(0, 1-load)^1.2;
    a = min(base + part, 45);
end

function l = lam_target(~, load, warm)
    if nargin < 3, warm = 1; end
    l = 1.0 - 0.11*min(max((load-0.65)/0.35, 0), 1);
    l = l*(1 - 0.22*(1-warm)^1.3);                  % cold-start enrichment
end

function sp = cal_spark_table()
    % Calibrated spark advance (deg BTDC) = min(best-torque advance, knock limit at KI 0.85), from the crank-angle
    % model sweeps (rows = MAP kPa, columns = rpm). Set 'use_cal_spark',false in build_engine to use the
    % ign_ctrl.m table instead.
    sp.rpm = [1000 1250 1500 1750 2000 2250 2500 2750 3000 3250 3500 3750 4000 4250 4500 4750 5000 5250 5500 5750 6000 6250 6500 6750 7000 7250 7500 7750 8000 8250 8500 8750 9000 9250 9500 9750 10000 10250 10500];
    sp.map = [20 25 30 35 40 45 50 55 60 65 70 75 80 85 90 95 100];
    sp.tab = [ ...
        27.0 29.5 31.9 34.1 36.0 37.4 38.4 39.1 40.1 41.3 42.3 42.8 43.1 43.6 44.2 44.6 44.9 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0;
        27.0 29.3 31.4 33.3 35.0 36.3 37.3 38.3 39.4 40.4 41.2 41.6 41.9 42.4 43.0 43.5 44.0 44.3 44.6 44.6 44.7 44.8 44.9 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0;
        26.9 28.9 30.8 32.5 34.0 35.2 36.3 37.4 38.4 39.3 40.0 40.4 40.8 41.4 42.1 42.7 43.2 43.6 43.9 44.0 44.1 44.3 44.6 44.8 44.8 44.9 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0;
        26.5 28.3 29.9 31.5 33.0 34.2 35.3 36.4 37.4 38.2 38.8 39.2 39.8 40.5 41.3 41.9 42.3 42.7 43.0 43.1 43.2 43.6 44.1 44.3 44.4 44.6 44.8 44.9 44.9 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0 45.0;
        25.7 27.4 29.0 30.6 32.0 33.2 34.3 35.4 36.4 37.1 37.7 38.1 38.7 39.6 40.4 41.0 41.4 41.7 41.9 41.9 42.1 42.6 43.1 43.4 43.6 44.0 44.3 44.6 44.7 44.7 44.7 44.8 44.9 45.0 45.0 45.0 45.0 45.0 45.0;
        24.5 26.3 28.1 29.6 31.0 32.2 33.3 34.5 35.4 36.1 36.6 37.1 37.7 38.6 39.5 40.0 40.3 40.6 40.7 40.8 40.9 41.3 41.8 42.1 42.5 42.9 43.4 43.7 43.9 44.0 44.2 44.4 44.7 44.9 44.9 44.9 44.9 44.9 44.9;
        23.3 25.2 27.0 28.6 29.9 31.1 32.3 33.5 34.4 35.0 35.5 36.0 36.7 37.6 38.4 39.0 39.3 39.5 39.6 39.6 39.7 40.0 40.4 40.8 41.2 41.6 42.1 42.5 42.8 43.0 43.3 43.7 44.1 44.4 44.5 44.6 44.6 44.6 44.6;
        22.2 24.1 26.0 27.6 28.9 30.1 31.3 32.4 33.4 34.0 34.4 34.9 35.6 36.5 37.3 37.8 38.2 38.4 38.5 38.5 38.6 38.9 39.2 39.5 39.8 40.3 40.7 41.2 41.5 41.8 42.2 42.7 43.2 43.5 43.7 43.7 43.7 43.8 43.8;
        21.0 23.0 24.9 26.5 27.9 29.1 30.2 31.4 32.3 32.9 33.3 33.8 34.6 35.3 36.0 36.5 36.9 37.2 37.4 37.5 37.6 37.8 38.1 38.3 38.6 39.0 39.5 39.9 40.2 40.5 40.9 41.4 41.9 42.2 42.5 42.5 42.5 42.6 42.7;
        19.8 22.0 23.9 25.5 26.9 28.1 29.2 30.3 31.2 31.8 32.3 32.8 33.5 34.1 34.7 35.2 35.8 36.2 36.5 36.7 36.9 37.0 37.1 37.3 37.5 37.9 38.3 38.6 39.0 39.3 39.6 40.0 40.4 40.8 41.1 41.3 41.4 41.4 41.5;
        18.8 21.0 22.9 24.6 26.0 27.2 28.3 29.3 30.2 30.8 31.4 31.9 32.5 32.9 33.4 34.0 34.6 35.3 35.8 36.1 36.2 36.3 36.3 36.4 36.5 36.8 37.2 37.6 37.9 38.2 38.5 38.8 39.2 39.6 39.9 40.2 40.4 40.5 40.7;
        17.7 20.0 22.0 23.7 25.1 26.4 27.5 28.3 29.2 30.0 30.7 31.3 31.6 31.9 32.3 32.8 33.6 34.4 35.2 35.6 35.7 35.7 35.6 35.6 35.7 36.0 36.3 36.7 37.0 37.3 37.6 37.9 38.3 38.7 39.0 39.3 39.6 39.8 40.0;
        16.2 18.8 21.1 22.9 24.5 25.7 26.8 27.5 28.3 29.3 30.2 30.7 30.9 31.0 31.3 31.7 32.5 33.6 34.6 35.2 35.3 35.2 35.1 35.0 35.1 35.3 35.6 35.9 36.2 36.5 36.9 37.2 37.5 37.8 38.2 38.5 38.9 39.1 39.3;
        14.0 17.0 19.8 22.0 23.7 25.1 26.1 26.8 27.6 28.7 29.7 30.3 30.3 30.3 30.4 30.7 31.4 32.7 33.9 34.6 34.8 34.7 34.6 34.5 34.5 34.7 34.9 35.2 35.5 35.8 36.2 36.5 36.8 37.2 37.5 37.9 38.2 38.5 38.8;
        11.4 14.9 18.2 20.8 22.8 24.4 25.4 26.1 26.9 28.1 29.2 29.8 29.9 29.7 29.7 29.9 30.6 31.9 33.2 34.0 34.3 34.3 34.3 34.2 34.2 34.3 34.5 34.7 35.0 35.4 35.7 36.0 36.3 36.7 37.1 37.5 37.7 38.1 38.4;
        9.7 13.4 16.9 19.8 22.1 23.8 24.9 25.6 26.4 27.6 28.8 29.4 29.5 29.4 29.2 29.4 30.1 31.4 32.7 33.6 33.9 34.1 34.1 34.0 34.0 34.1 34.3 34.5 34.8 35.1 35.5 35.8 36.2 36.6 37.0 37.3 37.6 37.9 38.2;
        9.1 12.9 16.4 19.4 21.8 23.4 24.4 25.1 26.0 27.2 28.5 29.2 29.4 29.2 29.0 29.2 29.9 31.2 32.5 33.3 33.7 33.9 34.0 34.0 34.0 34.1 34.2 34.5 34.8 35.1 35.4 35.8 36.1 36.6 37.0 37.3 37.5 37.8 38.2 ];
end

function A = throttle_area(E, u)
    alpha = (90*min(max(u,0),1))*pi/180;
    A = E.Ath_max*(1-cos(alpha)) + E.A_by;
    Aab = E.s.A_airbox_mm2*1e-6;
    A = 1/sqrt(1/A^2 + 1/Aab^2);
end

function [dur, delay] = burn_params(E, rpm, load, lam, xres)
    s = E.s;
    dur = s.burn_dur_deg*(rpm/6000)^0.12*(1+0.7*(1-load))*(1+8*(lam-1)^2)*(1+1.0*xres);
    delay = s.delay_deg*(rpm/3000)^0.2*(1+0.3*(1-load));
end

function [fmep, tfr] = friction_torque(E, rpm, pmax_bar, warm)
    if nargin < 4, warm = 1; end
    s = E.s; Sp = 2*E.stroke*rpm/60;
    fmep = s.FMEP_A + s.FMEP_B*pmax_bar + s.FMEP_C*Sp + s.FMEP_D*Sp^2;
    fmep = fmep*(1 + 1.2*(1-warm)^1.2);             % cold oil: higher viscous friction
    tfr = fmep*1e5*E.Vd/(4*pi);
end

function y = tabi(tb, T)
    x = (T-200)*0.1; if x < 0, x = 0; end; if x > 339.99, x = 339.99; end
    i = floor(x); f = x - i;
    y = tb(i+1)*(1-f) + tb(i+2)*f;
end

function m = orif(A, p0, T0, p1, gam, R)
    if A <= 0 || p0 <= 0, m = 0; return; end
    pr = p1/p0; pc = (2/(gam+1))^(gam/(gam-1));
    if pr < pc, pr = pc; end; if pr > 1, pr = 1; end
    psi = sqrt(2*gam/(gam-1)*(pr^(2/gam) - pr^((gam+1)/gam)));
    m = A*p0/sqrt(R*T0)*psi;
end

function V = paschen_vbd(p_Pa, T_K, gap_mm)
    pd = (p_Pa/133.322)*(300/T_K)*(gap_mm/10);
    A = 15; Bc = 365; gam = 0.01;
    den = log(A*pd) - log(log(1+1/gam));
    if pd <= 0 || den <= 0, V = NaN; else, V = Bc*pd/den; end
end

% ---------------------------------------------------------------------------------------------------
function [st, out, sc, fm, tfr, dur, delay, f] = run_cycle(E, st, rpm, u, spark_adv, lam, load_est, xres, tx, ...
        pmax_prev_bar, free, tl0, tl2, durmult, delmult, warm)
    if nargin < 16, warm = 1; end
    s = E.s; P = struct();
    P.pamb = E.pamb; P.Tamb = E.Tamb; P.Tin = s.T_intake_K; P.Vip = s.V_intake_L*1e-3; P.Vex = s.V_exhaust_L*1e-3;
    P.Vpt = s.V_port_L*1e-3; P.Ar = s.A_runner_mm2*1e-6; P.Lr = s.L_runner_mm*1e-3; P.Kr = s.K_runner;
    P.Vxp = s.V_xport_L*1e-3; P.Ahd = s.A_header_mm2*1e-6; P.Lh = s.L_header_mm*1e-3; P.Kh = s.K_header;
    P.ktau = s.knock_tau_mult; P.Atail = s.A_tail_mm2*1e-6; P.Ath = throttle_area(E, u);
    P.lam = lam; P.afrs = s.AFR_st; P.lhv = s.LHV; P.etac = s.eta_comb;
    f = 1/(lam*s.AFR_st);
    P.dTev = 0.35*330e3*f/1005;
    P.ths = -spark_adv;
    [dur, delay] = burn_params(E, rpm, load_est, lam, xres);
    P.delay = delay*delmult; P.dur = dur*durmult; P.wm = s.wiebe_m; P.kht = s.k_ht;
    P.Twh = E.Tamb + (s.T_wall_head_K + 90*load_est - E.Tamb)*warm;
    P.Twp = E.Tamb + (s.T_wall_piston_K + 110*load_est - E.Tamb)*warm;
    P.Twl = E.Tamb + (s.T_wall_liner_K + 60*load_est - E.Tamb)*warm;
    P.mrec = s.m_recip_kg; P.pcc = E.pamb; P.Tx = tx;
    if free, rr = st(6)*60/(2*pi); else, rr = rpm; end
    [fm, tfr] = friction_torque(E, rr, pmax_prev_bar, warm);
    P.Tfr = tfr; P.J = s.J_engine; P.TL0 = tl0; P.TL2 = tl2; P.free = free; P.ON = s.RON;
    P.thivc = s.IVC_deg; P.thevo = s.EVO_deg;
    [st, out, sc] = cycle_kernel(E, st, P);
end

function [st, out, sc] = cycle_kernel(E, st, P)
    R = 288.0; gf = 1.35; ge = 1.30;
    th = E.th; n = numel(th); dth = th(2)-th(1); dthr = dth*pi/180;
    B = E.bore; stroke = E.stroke; Ab = E.Ab; Vd = E.Vd;
    pamb = P.pamb; Tamb = P.Tamb; Tin = P.Tin; Vip = P.Vip; Vex = P.Vex; Atail = P.Atail; Ath = P.Ath;
    lam = P.lam; afrs = P.afrs; lhv = P.lhv; etac = P.etac; dTev = P.dTev; ths = P.ths;
    delay = P.delay; dur = P.dur; wm = P.wm; kht = P.kht; Ah = E.Ah; Ap = E.Ap;
    Twh = P.Twh; Twp = P.Twp; Twl = P.Twl; mrec = P.mrec; pcc = P.pcc; Tx = P.Tx; Tfr = P.Tfr;
    Jeng = P.J; TL0 = P.TL0; TL2 = P.TL2; free = P.free; ON = P.ON; thivc = P.thivc; thevo = P.thevo;
    Vpt = P.Vpt; Ar = P.Ar; Lr = P.Lr; Kr = P.Kr; Vxp = P.Vxp; Ahd = P.Ahd; Lh = P.Lh; Kh = P.Kh; ktau = P.ktau;
    V = E.V; dV = E.dV; dx = E.dx; d2x = E.d2x; Al = E.Al; Ai = E.Ai; Ae = E.Ae;
    tU = E.CVU; tB = E.CVB; uU = E.UU; uB = E.UB;
    f = 1/(lam*afrs); wa = 6.908;

    m_u = st(1); m_b = st(2); T = st(3); p_i = st(4); p_x = st(5); om = st(6); t = st(7); mth = st(8);
    p_v = st(9); mr = st(10); p_xp = st(11); mh = st(12);

    th0 = ths + delay; x0 = 0; started = false; mu0 = 0; Qtot = 0;
    pr_ = 0; Tr_ = 0; Vr_ = 1; haveref = false; Tu = T; pp = 1; KI = 0; air_in = 0;
    egt_num = 0; egt_den = 0; sum_dQc = 0; sum_dQw = 0; p_spark = 0; T_spark = 0; got_spark = false;
    p_ivc = 0; T_ivc = 0; m_ivc = 0; mb_ivc = 0; pmax = 0; thpmax = 0; Tmax = 0; ki_at_end = 0;
    out = zeros(n, 26);

    for k = 1:n
        thk = th(k); Vk = V(k); dVk = dV(k)*dthr;
        m = m_u + m_b; p = m*R*T/Vk; dt = dthr/om;

        % throttle (air box -> intake volume)
        pup = pamb;
        if pup > p_i
            mth = orif(Ath, pup, Tamb, p_i, gf, R);
            lim = 0.5*(pup-p_i)*Vip/(R*Tamb)/dt; if mth > lim, mth = lim; end
        else
            mth = -orif(Ath, p_i, Tin, pup, gf, R);
            lim = 0.5*(p_i-pup)*Vip/(R*Tin)/dt; if mth < -lim, mth = -lim; end
        end

        % intake runner (inertance)
        rho_r = p_v/(R*Tin); loss_r = Kr*0.5*mr*abs(mr)/(rho_r*Ar*Ar);
        mr = mr + (Ar/Lr)*(p_i - p_v - loss_r)*dt;

        % intake valves (port -> cylinder)
        mi = 0;
        if Ai(k) > 0
            if p_v > p
                mi = orif(Ai(k), p_v, Tin, p, gf, R);
                lim = 0.5*(p_v-p)/(R*Tin*(1/Vpt + 1/Vk))/dt; if mi > lim, mi = lim; end
            else
                mi = -orif(Ai(k), p, T, p_v, gf, R);
                lim = 0.5*(p-p_v)/(R*T*(1/Vpt + 1/Vk))/dt; if mi < -lim, mi = -lim; end
            end
        end

        % exhaust valves (cylinder -> port)
        me = 0;
        if Ae(k) > 0
            if p > p_xp
                me = orif(Ae(k), p, T, p_xp, ge, R);
                lim = 0.5*(p-p_xp)/(R*T*(1/Vk + 1/Vxp))/dt; if me > lim, me = lim; end
            else
                me = -orif(Ae(k), p_xp, Tx, p, ge, R);
                lim = 0.5*(p_xp-p)/(R*Tx*(1/Vk + 1/Vxp))/dt; if me < -lim, me = -lim; end
            end
        end

        % exhaust header (inertance) and tail pipe
        rho_h = p_xp/(R*Tx); loss_h = Kh*0.5*mh*abs(mh)/(rho_h*Ahd*Ahd);
        mh = mh + (Ahd/Lh)*(p_xp - p_x - loss_h)*dt;
        if p_x > pamb
            mt = orif(Atail, p_x, Tx, pamb, ge, R);
            lim = 0.5*(p_x-pamb)*Vex/(R*Tx)/dt; if mt > lim, mt = lim; end
        else
            mt = -orif(Atail, pamb, Tamb, p_x, ge, R);
            lim = 0.5*(pamb-p_x)*Vex/(R*Tx)/dt; if mt < -lim, mt = -lim; end
        end

        dmi = mi*dt; dme = me*dt;
        fresh_in = max(dmi, 0); out_i = max(-dmi, 0); out_e = max(dme, 0); burned_in = max(-dme, 0);
        dm_out = out_i + out_e; fu = m_u/m;
        air_in = air_in + (fresh_in - out_i*fu)/(1+f);

        % combustion (Wiebe)
        dxw = 0;
        yy = (thk + dth - th0)/dur;
        if yy > 0
            if yy > 3, yy = 3; end
            x1 = 1 - exp(-wa*yy^(wm+1));
            if ~started
                started = true; mu0 = m_u;
                m_f0 = mu0*f/(1+f); m_a0 = mu0/(1+f);
                mfc = min(m_f0, m_a0/afrs);
                Qtot = lhv*etac*mfc;
            end
            dxw = x1 - x0; x0 = x1;
        end
        xw = x0;
        dmc = mu0*dxw; if dmc > m_u, dmc = m_u; end
        dQc = Qtot*dxw;

        % Woschni heat transfer
        Sp = stroke*om/pi;
        if ~haveref && thk >= thivc && thk <= thevo
            haveref = true; pr_ = p; Tr_ = T; Vr_ = Vk; Tu = T; pp = p;
            p_ivc = p; T_ivc = T; m_ivc = m; mb_ivc = m_b;
        end
        if thk < thivc || thk > thevo
            w = 6.18*Sp;
        else
            w = 2.28*Sp;
            if thk >= ths && haveref
                pmot = pr_*(Vr_/Vk)^1.32; dpp = p - pmot;
                if dpp > 0, w = w + 3.24e-3*(Vd*Tr_/(pr_*Vr_))*dpp; end
            end
        end
        h = 3.26*B^(-0.2)*(p*1e-3)^0.8*T^(-0.53)*w^0.8*kht;
        dQw = h*(Ah*(T-Twh) + Ap*(T-Twp) + Al(k)*(T-Twl))*dt;

        % knock (Livengood-Wu, Douaud-Eyzat)
        if haveref && thk <= thevo
            if thk > thivc, Tu = Tu*(p/pp)^0.2537; pp = p; end
            if xw < 0.95 && Tu > 300
                tau = ktau*17.68*(ON/100)^3.402*(p/101325)^(-1.7)*exp(3800/Tu);
                KI = KI + dt*1e3/tau;
            end
        end
        if xw >= 0.95 && ki_at_end == 0, ki_at_end = KI; end

        % energy equation
        Tev = Tin - dTev;
        uu_T = tabi(uU, T); ub_T = tabi(uB, T);
        C = m_u*tabi(tU, T) + m_b*tabi(tB, T);
        dU = (-p*dVk - dQw + dQc - (ub_T-uu_T)*dmc ...
              + fresh_in*(tabi(uU, Tev) + R*Tev - uu_T) ...
              + burned_in*(tabi(uB, Tx) + R*Tx - ub_T) ...
              - dm_out*R*T);
        dT = dU/C;

        % record
        Tg = (p - pcc)*Ab*dx(k);
        Tinr = -mrec*dx(k)*d2x(k)*om*om;
        alpha = 0;
        if free, alpha = (Tg + Tinr - Tfr - TL0 - TL2*om*om)/(Jeng + mrec*dx(k)*dx(k)); end
        if haveref, Tuo = Tu; else, Tuo = T; end
        out(k,:) = [thk, t, om, Vk, p, T, m, m_b/m, xw, dQc, dQw, h, mi, me, mth, p_i, p_x, Tuo, KI, Tg, Tinr, ...
                    alpha, p_v, p_xp, mr, mh];
        if p > pmax, pmax = p; thpmax = thk; end
        if T > Tmax, Tmax = T; end
        if me > 0, egt_num = egt_num + me*dt*T; egt_den = egt_den + me*dt; end
        sum_dQc = sum_dQc + dQc; sum_dQw = sum_dQw + dQw;
        if ~got_spark && thk >= ths, got_spark = true; p_spark = p; T_spark = T; end

        % state update
        m_u = max(m_u + fresh_in - dm_out*fu - dmc, 0);
        m_b = m_b + burned_in - dm_out*(1-fu) + dmc;
        T = min(max(T + dT, 250), 3500);
        p_i = p_i + R*Tin/Vip*(mth - mr)*dt;
        p_v = p_v + R*Tin/Vpt*(mr - mi)*dt;
        p_xp = p_xp + R*Tx/Vxp*(me - mh)*dt;
        p_x = p_x + R*Tx/Vex*(mh - mt)*dt;
        p_i = max(p_i, 3000); p_v = max(p_v, 3000); p_x = max(p_x, 0.7*pamb); p_xp = max(p_xp, 0.5*pamb);
        om = max(om + alpha*dt, 20);
        t = t + dt;
    end
    st = [m_u, m_b, T, p_i, p_x, om, t, mth, p_v, mr, p_xp, mh];
    if egt_den > 0, egt = egt_num/egt_den; else, egt = 0; end
    if ki_at_end > 0, kie = ki_at_end; else, kie = KI; end
    sc = [KI, air_in, air_in*f, egt, sum_dQc, sum_dQw, p_spark, T_spark, p_ivc, T_ivc, m_ivc, mb_ivc, ...
          pmax, thpmax, Tmax, Qtot, kie, mu0];
end

% ---------------------------------------------------------------------------------------------------
function r = cycle_metrics(E, out, sc, fm, f, rpm_mean, lam, adv, dur, delay, load, u, warm)
    if nargin < 13, warm = 1; end
    s = E.s; p = out(:,5); V = out(:,4);
    Vn = circshift(V,-1); pn = circshift(p,-1);
    dW = 0.5*(p+pn).*(Vn-V);
    imep_n = sum(dW)/E.Vd;
    sel = out(:,1) >= -180 & out(:,1) < 180;
    W_g = sum(dW(sel)); imep_g = W_g/E.Vd; pmep = imep_n - imep_g;
    fmep = fm*1e5; bmep = imep_n - fmep;
    T_b = bmep*E.Vd/(4*pi); P_kw = T_b*rpm_mean*2*pi/60/1e3;
    air = sc(2); fuel = air*f; ve = air/(E.rho_ref*E.Vd);
    cyc_time = 120/rpm_mean; fuel_gps = fuel/cyc_time*1e3; air_gps = air/cyc_time*1e3;
    if P_kw > 1e-6, bsfc = fuel_gps*3600/P_kw; else, bsfc = NaN; end
    th = out(:,1); xw = out(:,9);
    Qfuel = fuel*s.LHV;
    dp = gradient(p, th);
    % exhaust-port heat loss: gas cools towards the port wall (~650 K); effectiveness falls with mass flow
    egt_valve = sc(4); m_exh = air_gps + fuel_gps;
    eff = min(max(0.30*(12/max(m_exh,0.5))^0.3, 0.10), 0.50);
    if egt_valve > 650, egt = egt_valve - eff*(egt_valve - 650); else, egt = egt_valve; end
    % burned-zone temperature estimate (adiabatic flame T from the model's own energy tables, then isentropic)
    i50 = find(xw >= 0.5, 1, 'first'); if isempty(i50), [~, i50] = max(p); end
    Tu50 = min(max(out(i50,18), 200), 3600); p50 = out(i50,5);
    Qspec = s.LHV*s.eta_comb*min(f, 1/s.AFR_st)/(1+f);
    ytar = min(max(interp1(E.TG, E.UU, Tu50) + Qspec, E.UB(1)), E.UB(end));
    Tb50 = interp1(E.UB, E.TG, ytar);
    Tb_pk = min(Tb50*(max(sc(13), p50)/p50)^0.2, 3300);
    % engine-out emissions: CORRELATIONS (order of magnitude), not chemical kinetics
    xres_ = sc(12)/max(sc(11), eps);
    g_lam = exp(-((lam-1.07)/0.12)^2);
    no_ppm = 3200*exp(-38000*(1/Tb_pk - 1/2750))*g_lam*max(0.2, 1-2.5*xres_)*(3000/max(rpm_mean,800))^0.4;
    if lam < 1, co_pct = 0.4 + 48*(1-lam); else, co_pct = 0.3; end
    hc_ppm = 1100*(1 + 0.8*(1-min(load,1)))*(1 + 4*max(0,1-lam))*(1 + 2*(1-warm));
    nox_gs = no_ppm*1e-6*(m_exh/28.8)*46;
    if P_kw > 0.3, nox_gkwh = nox_gs*3600/P_kw; else, nox_gkwh = NaN; end
    r = struct('rpm', rpm_mean, 'throttle', u, 'MAP_ratio', load, 'spark_adv_deg', adv, 'lambda', lam, ...
        'IMEP_gross_bar', imep_g/1e5, 'IMEP_net_bar', imep_n/1e5, 'PMEP_bar', -pmep/1e5, 'FMEP_bar', fm, ...
        'BMEP_bar', bmep/1e5, 'torque_Nm', T_b, 'power_kW', P_kw, 'power_PS', P_kw*1.35962, 'VE', ve, ...
        'air_flow_g_s', air_gps, 'fuel_flow_g_s', fuel_gps, 'BSFC_g_kWh', bsfc, ...
        'eta_ind_gross', W_g/max(Qfuel,eps), 'wall_loss_frac', sc(6)/max(Qfuel,eps), ...
        'p_max_bar', sc(13)/1e5, 'theta_pmax_deg', sc(14), 'dp_dtheta_max_bar_deg', max(dp)/1e5, ...
        'T_max_K', sc(15), 'EGT_K', egt, 'EGT_valve_K', egt_valve, 'T_burned50_K', Tb50, 'T_burned_pk_K', Tb_pk, ...
        'NOx_ppm', no_ppm, 'NOx_g_kWh', nox_gkwh, 'CO_pct', co_pct, 'HC_ppm', hc_ppm, 'MFB10_deg', crossing(th,xw,0.1), 'MFB50_deg', crossing(th,xw,0.5), ...
        'MFB90_deg', crossing(th,xw,0.9), 'burn_dur_deg', dur, 'ign_delay_deg', delay, 'knock_integral', sc(17), ...
        'trapped_mass_mg', sc(11)*1e6, 'residual_frac', sc(12)/max(sc(11),eps), 'p_spark_bar', sc(7)/1e5, ...
        'T_spark_K', sc(8), 'Vbd_kV', paschen_vbd(sc(7), sc(8), s.spark_gap_mm)/1e3, ...
        'p_intake_mean_kPa', mean(out(:,16))/1e3, 'p_exhaust_mean_kPa', mean(out(:,17))/1e3, ...
        'torque_pulse_pp_Nm', max(out(:,20)+out(:,21)) - min(out(:,20)+out(:,21)), ...
        'speed_ripple_pct', 100*(max(out(:,3))-min(out(:,3)))/mean(out(:,3)));
end

function a = crossing(th, xw, level)
    a = NaN; if max(xw) < level, return; end
    i = find(xw >= level, 1, 'first');
    if i == 1, a = th(1); return; end
    a = th(i-1) + (level - xw(i-1))/(xw(i) - xw(i-1))*(th(i) - th(i-1));
end

% ---------------------------------------------------------------------------------------------------
function [mean_m, hist, st, E] = steady_point(E, rpm, u, n_conv, n_stat, seed, knock_ctl, ccv, spark_override, lam_override)
    rng(seed);
    om = rpm*2*pi/60;
    p_i0 = E.pamb*min(0.25 + 4*u, 1);
    st = [0, E.pamb*E.V(1)/(E.R*900), 900, p_i0, E.pamb*1.03, om, 0, 0, p_i0, 0, E.pamb*1.03, 0];
    retard = 0; pmax_prev = 40; tx = 850; load = st(4)/E.pamb; xres = 0.05;
    hist = [];
    for c = 1:(n_conv + n_stat)
        stat = c > n_conv;
        if isempty(lam_override), lam = lam_target(E, load); else, lam = lam_override; end
        if isempty(spark_override), adv = spark_advance(E, rpm, load); else, adv = spark_override; end
        if knock_ctl && isempty(spark_override), adv_eff = adv - retard; else, adv_eff = adv; end
        if ccv && stat
            sig = E.s.ccv_scale*(0.03 + 0.07*(1-load)^1.5);
            dm = max(0.7, 1 + sig*randn); ddm = max(0.6, 1 + 2*sig*randn);
        else
            dm = 1; ddm = 1;
        end
        [st, out, sc, fm, ~, dur, delay, f] = run_cycle(E, st, rpm, u, adv_eff, lam, load, xres, tx, pmax_prev, ...
            false, 0, 0, dm, ddm);
        sel = out(:,1) > -300 & out(:,1) < -130;
        load_meas = mean(out(sel,16))/E.pamb;
        m = cycle_metrics(E, out, sc, fm, f, rpm, lam, adv_eff, dur, delay, load_meas, u);
        load = load_meas;
        if isfinite(m.residual_frac), xres = m.residual_frac; else, xres = 0.05; end
        pmax_prev = m.p_max_bar;
        if m.EGT_K > 400, tx = 0.8*m.EGT_K + 0.2*400; end
        if knock_ctl
            if m.knock_integral >= 1.0, retard = min(retard + 1.5, 12); else, retard = max(retard - 0.2, 0); end
        end
        m.spark_retard_deg = retard;
        if isempty(hist), hist = m; else, hist(end+1) = m; end %#ok<AGROW>
    end
    E.out = out; E.sc = sc;
    st_rows = hist(n_conv+1:end);
    mean_m = st_rows(1);
    fn = fieldnames(mean_m);
    for i = 1:numel(fn)
        mean_m.(fn{i}) = mean([st_rows.(fn{i})], 'omitnan');
    end
    imep = [st_rows.IMEP_net_bar]; pm = [st_rows.p_max_bar];
    mean_m.IMEP_net_COV_pct = 100*std(imep)/abs(mean(imep));
    mean_m.pmax_COV_pct = 100*std(pm)/mean(pm);
    mean_m.knock_cycles_pct = 100*mean([st_rows.knock_integral] >= 1.0);
end

function T = crank_table(E)
    o = E.out; om = o(:,3);
    names = {'theta_deg','time_s','omega_rad_s','V_m3','p_cyl_Pa','T_cyl_K','m_cyl_kg','xb_massburned', ...
        'xw_wiebe','dQcomb_J','dQwall_J','h_conv_W_m2K','mdot_int_kg_s','mdot_exh_kg_s','mdot_throttle_kg_s', ...
        'p_intake_plenum_Pa','p_exhaust_collector_Pa','T_unburned_K','knock_integral','torque_gas_Nm', ...
        'torque_inertia_Nm','alpha_rad_s2','p_intake_port_Pa','p_exhaust_port_Pa','mdot_runner_kg_s','mdot_header_kg_s'};
    T = array2table(o, 'VariableNames', names);
    T.lift_int_m = E.lift_i; T.lift_exh_m = E.lift_e; T.Aeff_int_m2 = E.Ai; T.Aeff_exh_m2 = E.Ae;
    T.x_piston_m = E.x; T.v_piston_m_s = E.dx.*om;
    T.F_inertia_N = -E.s.m_recip_kg*(om.^2.*E.d2x + o(:,22).*E.dx);
end

% ---------------------------------------------------------------------------------------------------
function [TS, CY, TEETH] = run_transient(E, rpm0, u1, t_step, t_end, tl0, tl2)
    rng(5); om0 = rpm0*2*pi/60;
    trq = @(u) steady_point(E, rpm0, u, 26, 2, 1, false, false, [], []).torque_Nm - (tl0 + tl2*om0^2);
    u0 = fzero(trq, [0.02 0.6], optimset('TolX', 1e-3));
    [m0, ~, st] = steady_point(E, rpm0, u0, 30, 2, 1, false, false, [], []);
    st(7) = 0; load = m0.MAP_ratio; xres = m0.residual_frac; pmax_prev = m0.p_max_bar;
    tx = 0.8*m0.EGT_K + 0.2*400; rpm_meas = rpm0; retard = 0; c = 0;
    k_prev = NaN; t_prev = NaN;
    ser = []; cyc = []; teeth = [];
    while st(7) < t_end
        t_c = st(7);
        if t_c < t_step, u = u0; else, u = u1; end
        lam = lam_target(E, load);
        adv = spark_advance(E, rpm_meas, load) - retard;
        rpm_true = st(6)*60/(2*pi);
        sig = E.s.ccv_scale*(0.03 + 0.07*(1-load)^1.5);
        dm = max(0.7, 1 + sig*randn); dd = max(0.6, 1 + 2*sig*randn);
        [st, o, sc, fm, ~, dur, delay, f] = run_cycle(E, st, rpm_true, u, adv, lam, load, xres, tx, pmax_prev, ...
            true, tl0, tl2, dm, dd);
        t_a = o(1,2); t_b = st(7); rpm_cyc = 120/(t_b - t_a);
        sel = o(:,1) > -300 & o(:,1) < -130; load_meas = mean(o(sel,16))/E.pamb;
        met = cycle_metrics(E, o, sc, fm, f, rpm_cyc, lam, adv, dur, delay, load_meas, u);
        met.cycle = c; met.time_s = t_a; met.rpm_ecu_at_spark = rpm_meas; met.spark_retard_deg = retard;
        met.rpm_start = rpm_true; met.rpm_end = st(6)*60/(2*pi);
        if isempty(cyc), cyc = met; else, cyc(end+1) = met; end %#ok<AGROW>
        % 60-2 wheel edges (a tooth every 6 deg, teeth 59 and 60 missing)
        A = o(:,1) + 360 + 720*c;
        for k = ceil(A(1)/6):floor(A(end)/6)
            if mod(k,60) >= 58, continue; end
            te = interp1(A, o(:,2), 6*k); rt = interp1(A, o(:,3), 6*k)*60/(2*pi);
            rm = NaN;
            if ~isnan(k_prev), rm = (k - k_prev)/(te - t_prev); rpm_meas = rm; end
            teeth = [teeth; k, 6*k, te, rt, rm]; %#ok<AGROW>
            k_prev = k; t_prev = te;
        end
        sl = 1:4:size(o,1);
        ser = [ser; o(sl,2), A(sl), o(sl,3)*60/(2*pi), o(sl,5)/1e5, o(sl,6), o(sl,20)+o(sl,21), ...
               u*ones(numel(sl),1), o(sl,16)/1e3]; %#ok<AGROW>
        load = load_meas; if isfinite(met.residual_frac), xres = met.residual_frac; end
        pmax_prev = met.p_max_bar;
        if met.EGT_K > 400, tx = 0.8*met.EGT_K + 0.2*400; end
        if met.knock_integral >= 1.0, retard = min(retard + 1.5, 12); else, retard = max(retard - 0.2, 0); end
        c = c + 1;
    end
    TS = array2table(ser, 'VariableNames', {'time_s','crank_angle_abs_deg','rpm_instant','p_cyl_bar','T_cyl_K', ...
        'torque_gas_plus_inertia_Nm','throttle','p_intake_plenum_kPa'});
    TEETH = array2table(teeth, 'VariableNames', {'tooth_index','tooth_angle_deg','edge_time_s','rpm_true','rpm_ecu_measured'});
    TEETH.rpm_error_pct = 100*(TEETH.rpm_ecu_measured - TEETH.rpm_true)./TEETH.rpm_true;
    CY = struct2table(cyc);
end

% ---------------------------------------------------------------------------------------------------
%  Dynamic scenarios: ECU with speed-density + throttle feed-forward fuelling, X-tau wall wetting,
%  idle speed PI control, first-order engine warm-up.  Assumed (no data): thermal time constant 240 s,
%  wetting X = 0.15..0.60 and tau = 0.5..2.5 s (hot..cold), idle target 1450 rpm, 0.8 Nm idle load.
% ---------------------------------------------------------------------------------------------------
function [X, tau] = wetting(warm)
    X = 0.15 + 0.45*(1-warm); tau = 0.5 + 2.0*(1-warm);
end

function S = new_state(E, rpm, u, warm, seed_cycles)
    [m0, ~, st] = steady_point(E, rpm, u, seed_cycles, 2, 1, false, false, [], []);
    st(7) = 0;
    S = struct('st', st, 'load', m0.MAP_ratio, 'xres', m0.residual_frac, 'tx', 0.8*m0.EGT_valve_K + 0.2*400, ...
        'pmax', m0.p_max_bar, 'warm', warm, 'retard', 0, 'film', 0, 'film_e', 0, 'u_prev', u, ...
        'map0', st(4)/E.pamb, 'air_prev', m0.air_flow_g_s*1e-3*120/rpm);
end

function [met, S] = dyn_cycle(E, S, u, tl0, tl2, wet)
    st = S.st; rpm = st(6)*60/(2*pi); warm = S.warm; load = S.load;
    lam_t = lam_target(E, load, warm);
    adv = spark_advance(E, rpm, load) - S.retard;
    AFR = E.s.AFR_st;
    % speed-density: last cycle's air scaled by the MAP sample at cycle start, plus throttle (alpha-N) feed-forward
    map0 = st(4)/E.pamb;
    map_scale = min(max(map0/max(S.map0, 0.05), 0.5), 3.0); S.map0 = map0;
    tps_scale = (0.2 + 0.8*max(u,0)^0.45)/(0.2 + 0.8*max(S.u_prev,0)^0.45); S.u_prev = u;
    map_scale = map_scale*tps_scale;
    m_tgt = S.air_prev*map_scale/(lam_t*AFR);
    T_cyc = 120/rpm;
    if wet, [X, tau] = wetting(warm); else, X = 0; tau = 1; end
    a = min(1, T_cyc/tau);
    Xe = 0.6*X; ae = min(1, T_cyc/(0.6*tau + 0.2));          % ECU's imperfect (60 %) estimate of the film
    if wet, m_cmd = max(0, (m_tgt - ae*S.film_e)/(1 - Xe)); else, m_cmd = m_tgt; end
    S.film_e = S.film_e + Xe*m_cmd - ae*S.film_e;
    m_cyl = (1-X)*m_cmd + a*S.film;
    S.film = S.film + X*m_cmd - a*S.film;
    sig = E.s.ccv_scale*(0.03 + 0.07*(1-load)^1.5);
    dm = max(0.7, 1 + sig*randn); dd = max(0.6, 1 + 2*sig*randn);
    st0 = st;
    [st, o, sc, fm, ~, dur, delay, f] = run_cycle(E, st, rpm, u, adv, lam_t, load, S.xres, S.tx, S.pmax, true, tl0, tl2, dm, dd, warm);
    air = sc(2); lam_eff = lam_t;
    if wet && m_cyl > 0
        lam_eff = min(max(air/(m_cyl*AFR), 0.60), 1.90);
        if abs(lam_eff - lam_t) > 0.004
            [st, o, sc, fm, ~, dur, delay, f] = run_cycle(E, st0, rpm, u, adv, lam_eff, load, S.xres, S.tx, S.pmax, true, tl0, tl2, dm, dd, warm);
        end
    end
    t_a = o(1,2); t_b = st(7); rpm_cyc = 120/(t_b - t_a);
    sel = o(:,1) > -300 & o(:,1) < -130; load_meas = mean(o(sel,16))/E.pamb;
    met = cycle_metrics(E, o, sc, fm, f, rpm_cyc, lam_eff, adv, dur, delay, load_meas, u, warm);
    met.time_s = t_a; met.rpm_start = rpm; met.rpm_end = st(6)*60/(2*pi); met.lambda_commanded = lam_t;
    met.film_mg = S.film*1e6; met.warm = warm; met.spark_retard_deg = S.retard; met.load_est_used = load;
    S.st = st; S.load = load_meas;
    if isfinite(met.residual_frac), S.xres = met.residual_frac; end
    S.pmax = met.p_max_bar;
    if met.EGT_valve_K > 400, S.tx = 0.8*met.EGT_valve_K + 0.2*400; end
    S.air_prev = air;
    if met.knock_integral >= 1.0, S.retard = min(S.retard + 1.5, 12); else, S.retard = max(S.retard - 0.2, 0); end
end

function rows = run_idle_warmup(t_end, warm0)
    E = build_engine('J_engine', 0.075); rng(2);
    S = new_state(E, 1450, 0.02, warm0, 12); S.warm = warm0; integ = 0.02; rows = [];
    while S.st(7) < t_end
        rpm = S.st(6)*60/(2*pi); err = 1450 - rpm; dt_cyc = 120/max(rpm, 300);
        integ = min(max(integ + 6e-5*err*dt_cyc, 0), 0.12);
        u = min(max(1.2e-5*err + integ, 0), 0.12);
        [met, S] = dyn_cycle(E, S, u, 0.8, 0.0, true);
        S.warm = min(S.warm + (1-S.warm)*dt_cyc/(240/(0.7 + 0.3*min(met.MAP_ratio/0.4, 1.5))), 1);
        if isempty(rows), rows = met; else, rows(end+1) = met; end %#ok<AGROW>
    end
end

function rows = run_step(warm, wet)
    E = build_engine('J_engine', 0.075); rng(3);
    tl0 = 3.0; tl2 = 1.5e-5; u_hi = 0.35; t_up = 0.6; t_dn = 2.4; t_end = 4.0;
    om3 = 3000*2*pi/60;
    resid = @(u) steady_point(E, 3000, u, 26, 2, 1, false, false, [], []).torque_Nm - (tl0 + tl2*om3^2);
    u0 = fzero(resid, [0.02 0.6], optimset('TolX', 1e-3));
    S = new_state(E, 3000, u0, warm, 30); S.warm = warm;
    m0_ = S.air_prev/(lam_target(E, S.load, warm)*E.s.AFR_st); Tc_ = 120/3000; [Xw, tw] = wetting(warm);
    if wet
        S.film = Xw*m0_/min(1, Tc_/tw); S.film_e = 0.6*Xw*m0_/min(1, Tc_/(0.6*tw + 0.2));
    end
    rows = [];
    while S.st(7) < t_end
        t = S.st(7);
        if t < t_up, u = u0; ph = 'cruise'; elseif t < t_dn, u = u_hi; ph = 'tip-in'; else, u = u0; ph = 'tip-out'; end
        [met, S] = dyn_cycle(E, S, u, tl0, tl2, wet);
        met.phase = ph;
        if isempty(rows), rows = met; else, rows(end+1) = met; end %#ok<AGROW>
    end
end

% ---------------------------------------------------------------------------------------------------
%  Workspace export helpers
% ---------------------------------------------------------------------------------------------------
function names = export_vars(prefix, T)
    % Every numeric field / table column becomes  <prefix>_<name>  in the base workspace.
    names = {};
    if isstruct(T) && numel(T) > 1, T = struct2table(T); end
    if istable(T)
        fn = T.Properties.VariableNames; get = @(k) T.(fn{k});
    else
        fn = fieldnames(T); get = @(k) T.(fn{k});
    end
    for k = 1:numel(fn)
        v = get(k);
        if (isnumeric(v) || islogical(v)) && ~isempty(v)
            nm = matlab.lang.makeValidName([prefix '_' fn{k}]);
            assignin('base', nm, double(v));
            names{end+1} = nm; %#ok<AGROW>
        end
    end
end

function names = export_ts(prefix, t, T, hold)
    % Every numeric table column becomes a timeseries  <prefix>_<name>  (usable in Simulink From Workspace blocks).
    names = {}; fn = T.Properties.VariableNames;
    for k = 1:numel(fn)
        v = T.(fn{k});
        if ~isnumeric(v) || numel(v) ~= numel(t) || strcmp(fn{k}, 'time_s'), continue; end
        nm = matlab.lang.makeValidName([prefix '_' fn{k}]);
        ts = timeseries(double(v(:)), double(t(:)), 'Name', nm);
        if hold, ts = setinterpmethod(ts, 'zoh'); end
        assignin('base', nm, ts);
        names{end+1} = nm; %#ok<AGROW>
    end
end