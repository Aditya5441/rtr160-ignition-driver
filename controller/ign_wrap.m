function gate = ign_wrap(u)
%IGN_WRAP  Wrapper for the Interpreted MATLAB Fcn block.
%
%  Mux order, 12 inputs (preferred, matches ign_ctrl):
%     u = [t; Ipri; Vbat; rpm; MAP; trig; cam; knock; TPS; ECT; IAT; enable]
%  Legacy 10-input order is still accepted:
%     u = [t; Ipri; Vbat; rpm; MAP; trig; TPS; ECT; IAT; enable]
%
%  cam / knock that are missing (10-input Mux) or NaN are, ONLY when ign_engine_cam_knock = true in the base workspace,
%  taken from the timeseries exported by Engine_model.m
%  (cam_720 and cyc_knock_integral, zero-order hold, looked up by simulation time). Knock is converted to a 0/1 event
%  with the engine model's own threshold (knock integral >= 1). If those variables are not in the base workspace
%  the inputs stay NaN (old behaviour: fire on every TDC, no knock retard).
%
%  The Mux output must pass through a Unit Delay whose sample time is Ts_ctrl (base workspace, default 10e-6),
%  the same value ign_ctrl uses for cal.Ts.
persistent camS knS loaded

u = u(:);
n = numel(u);
if n >= 12
    u = u(1:12);
    cam = u(7);  knock = u(8);  tps = u(9);  ect = u(10);  iat = u(11);  enable = u(12);
else
    if n < 10, u = [u; nan(10-n,1)]; end
    u = u(1:10);
    cam = NaN;  knock = NaN;  tps = u(7);  ect = u(8);  iat = u(9);  enable = u(10);
end
t = u(1);

if isempty(loaded) || t <= 0                       % first call or new run: (re)load and rewind the engine signals
    loaded = true;
    useEng = false;
    try, useEng = logical(evalin('base', 'ign_engine_cam_knock')); catch, end     % opt-in: ign_engine_cam_knock = true in the base workspace
    if useEng
        camS = loadTs('cam_720');
        knS  = loadTs('cyc_knock_integral');
    else
        camS = [];  knS = [];
    end
end
if isnan(cam)
    [v, camS] = zoh(camS, t);
    if ~isnan(v), cam = double(v > 0.5); end
end
if isnan(knock)
    [v, knS] = zoh(knS, t);
    if ~isnan(v), knock = double(v >= 1.0); end
end

gate = ign_ctrl(u(1), u(2), u(3), u(4), u(5), u(6), cam, knock, tps, ect, iat, enable);
end

function s = loadTs(name)
s = [];
try
    if evalin('base', ['exist(''' name ''',''var'')'])
        x = evalin('base', name);
        if isa(x, 'timeseries')
            s = struct('t', double(x.Time(:)), 'v', double(x.Data(:)), 'i', 1);
        end
    end
catch
end
end

function [v, s] = zoh(s, t)
v = NaN;
if isempty(s) || isempty(s.t), return; end
i = s.i;
if s.t(i) > t, i = 1; end                          % time went backwards: rewind
while i < numel(s.t) && s.t(i+1) <= t, i = i + 1; end
s.i = i;
v = s.v(i);
end