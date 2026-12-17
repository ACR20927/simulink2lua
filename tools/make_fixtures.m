function make_fixtures(outdir)
%MAKE_FIXTURES Build real Simulink models, save them as .slx/.mdl and record
% reference simulation data used to validate simulink2lua.
%
%   make_fixtures                 -> writes to tests/fixtures
%   make_fixtures('some/dir')
%
% Each model is simulated with fixed-step ode1 (dt = 0.01); all Outport
% signals are written to <model>_ref.csv (t, y1, y2, ...), the external input
% matrix to <model>_in.csv (t, u1, u2).

if nargin < 1
    outdir = 'tests/fixtures';
end
if ~(numel(outdir) > 1 && outdir(2) == ':')
    outdir = fullfile(pwd, outdir);
end
if ~exist(outdir, 'dir')
    mkdir(outdir);
end
logf = fullfile(outdir, 'make_fixtures.log');
if exist(logf, 'file')
    delete(logf);
end
diary off;
diary(logf);
diary on;
fprintf('MATLAB %s  outdir=%s\n', version, outdir);

%  name        T     nIn
specs = { ...
    'arith',    1.0,  2; ...
    'sources',  1.0,  0; ...
    'discrete', 1.0,  1; ...
    'cont',     2.0,  2; ...
    'logic',    1.0,  2; ...
    'ctrl',     2.0,  2; ...
    'subsys',   1.0,  2; ...
    'enable',   0.2,  0; ...
    'while',    0.05, 0; ...
    'misc',     0.10, 0; ...
    'dsloop',   0.4,  0; ...
};

for k = 1:size(specs, 1)
    name = specs{k, 1};
    T    = specs{k, 2};
    nIn  = specs{k, 3};
    mdl  = ['fx_' name];
    slx_path = fullfile(outdir, [mdl '.slx']);
    mdl_path = fullfile(outdir, [mdl '.mdl']);
    fprintf('\n=========== BUILD %s ===========\n', mdl);
    bdclose('all');
    leftovers = dir(fullfile(outdir, [mdl '.*']));
    for li = 1:numel(leftovers)
        delete(fullfile(outdir, leftovers(li).name));
    end
    try
        feval(['build_' name], mdl);
        configure_inputs(mdl, T, nIn);
        set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode1', ...
            'FixedStep', '0.01', 'StartTime', '0', 'StopTime', num2str(T), ...
            'ReturnWorkspaceOutputs', 'on', 'SaveOutput', 'on', ...
            'SaveTime', 'on', 'OutputSaveName', 'yout', ...
            'SaveFormat', 'Array', 'SignalLogging', 'off', ...
            'SaveState', 'off', 'LimitDataPoints', 'off');

        simout = sim(mdl);
        tout = simout.tout;
        yout = simout.yout;
        fprintf('SIM_OK %s: tout %dx%d yout %dx%d\n', mdl, size(tout, 1), ...
            size(tout, 2), size(yout, 1), size(yout, 2));
        yout = reshape(yout, numel(tout), []);
        writematrix([tout yout], fullfile(outdir, [mdl '_ref.csv']));
        if nIn > 0
            ext_in = evalin('base', 'ext_in');
            writematrix(ext_in, fullfile(outdir, [mdl '_in.csv']));
        end

        % ---- save a copy in both container formats ----------------------
        try
            save_system(mdl, slx_path);
        catch ME
            fprintf('SLX_SAVE_FAIL %s: %s\n', mdl, ME.message);
        end
        bdclose('all');
        restore_backup(slx_path);
        try
            load_system(slx_path);
            save_system(mdl, mdl_path);
            fprintf('SAVE_OK %s (slx + mdl)\n', mdl);
        catch ME
            fprintf('MDL_SAVE_FAIL %s: %s\n', mdl, ME.message);
        end
        bdclose('all');
        restore_backup(slx_path);
    catch ME
        fprintf('MODEL_FAIL %s: %s\n', mdl, ME.message);
        disp(getReport(ME, 'extended', 'hyperlinks', 'off'));
    end
    bdclose('all');
end
fprintf('\nDONE\n');
diary off;
end

function restore_backup(p)
bak = [p '.r2024b'];
if exist(bak, 'file') && ~exist(p, 'file')
    movefile(bak, p);
end
end

% -------------------------------------------------------------------------
% helpers
% -------------------------------------------------------------------------
function configure_inputs(mdl, T, nIn)
t = (0:0.01:T)';
u1 = 1.5 + sin(2*pi*0.7*t);
u2 = 0.4 + 0.3*cos(2*pi*1.9*t);
switch nIn
    case 0
        set_param(mdl, 'LoadExternalInput', 'off');
    case 1
        ext_in = [t u1];
        assignin('base', 'ext_in', ext_in);
        set_param(mdl, 'LoadExternalInput', 'on', 'ExternalInput', 'ext_in');
    otherwise
        ext_in = [t u1 u2];
        assignin('base', 'ext_in', ext_in);
        set_param(mdl, 'LoadExternalInput', 'on', 'ExternalInput', 'ext_in');
end
end

function b = addb(mdl, lib, name, varargin)
b = [mdl '/' name];
add_block(lib, b, varargin{:});
end

function setp(b, name, val)
try
    set_param(b, name, val);
catch ME
    fprintf('SETP_FAIL %s .%s = %s : %s\n', b, name, val, ME.message);
end
end

function lnk(mdl, src, sp, dst, dp)
try
    % src / dst are block paths relative to the model root; lines are created
    % in the system that owns the blocks
    [sparent, sname] = split_last(src);
    [dparent, dname] = split_last(dst);
    if ~strcmp(sparent, dparent)
        error('endpoints are in different systems: %s vs %s', src, dst);
    end
    parent = mdl;
    if ~isempty(sparent)
        parent = [mdl '/' sparent];
    end
    add_line(parent, sprintf('%s/%d', sname, sp), sprintf('%s/%d', dname, dp));
catch ME
    fprintf('LINE_FAIL %s/%d -> %s/%d : %s\n', src, sp, dst, dp, ME.message);
end
end

function [parent, name] = split_last(path)
idx = find(path == '/', 1, 'last');
if isempty(idx)
    parent = '';
    name = path;
else
    parent = path(1:idx-1);
    name = path(idx+1:end);
end
end

function outp(mdl, name, port, src, sport)
addb(mdl, 'simulink/Sinks/Out1', name, 'Port', num2str(port));
lnk(mdl, src, sport, name, 1);
end

function inp(mdl, name, port)
addb(mdl, 'simulink/Sources/In1', name, 'Port', num2str(port));
end

function mksub(mdl, name)
addb(mdl, 'simulink/Ports & Subsystems/Subsystem', name);
Simulink.SubSystem.deleteContents([mdl '/' name]);
end

% -------------------------------------------------------------------------
% model 1: arithmetic / math blocks
% -------------------------------------------------------------------------
function build_arith(mdl)
new_system(mdl);
inp(mdl, 'In1', 1);
inp(mdl, 'In2', 2);

% scalar gain
addb(mdl, 'simulink/Math Operations/Gain', 'G1', 'Gain', '2.5');
lnk(mdl, 'In1', 1, 'G1', 1);
outp(mdl, 'Out1', 1, 'G1', 1);

% matrix gain applied to a muxed vector
addb(mdl, 'simulink/Signal Routing/Mux', 'M1', 'Inputs', '2');
lnk(mdl, 'In1', 1, 'M1', 1);
lnk(mdl, 'In2', 1, 'M1', 2);
addb(mdl, 'simulink/Math Operations/Gain', 'Gmat', 'Gain', '[0.5 2; -1 1]', ...
    'Multiplication', 'Matrix(K*u)');
lnk(mdl, 'M1', 1, 'Gmat', 1);
outp(mdl, 'Out2', 2, 'Gmat', 1);

% sum +- / product */
addb(mdl, 'simulink/Math Operations/Sum', 'Sum1', 'Inputs', '+-');
lnk(mdl, 'G1', 1, 'Sum1', 1);
lnk(mdl, 'In2', 1, 'Sum1', 2);
outp(mdl, 'Out3', 3, 'Sum1', 1);

addb(mdl, 'simulink/Math Operations/Product', 'Prod1', 'Inputs', '*/');
lnk(mdl, 'Sum1', 1, 'Prod1', 1);
lnk(mdl, 'In2', 1, 'Prod1', 2);
outp(mdl, 'Out4', 4, 'Prod1', 1);

% bias -> saturation
addb(mdl, 'simulink/Math Operations/Bias', 'Bias1', 'Bias', '0.25');
lnk(mdl, 'Prod1', 1, 'Bias1', 1);
addb(mdl, 'simulink/Discontinuities/Saturation', 'Sat1', ...
    'UpperLimit', '5', 'LowerLimit', '-5');
lnk(mdl, 'Bias1', 1, 'Sat1', 1);
outp(mdl, 'Out5', 5, 'Sat1', 1);

% difference -> sign + abs
addb(mdl, 'simulink/Math Operations/Sum', 'Sum2', 'Inputs', '+-');
lnk(mdl, 'In1', 1, 'Sum2', 1);
lnk(mdl, 'In2', 1, 'Sum2', 2);
addb(mdl, 'simulink/Math Operations/Sign', 'Sign1');
lnk(mdl, 'Sum2', 1, 'Sign1', 1);
outp(mdl, 'Out6', 6, 'Sign1', 1);
addb(mdl, 'simulink/Math Operations/Abs', 'Abs1');
lnk(mdl, 'Sum2', 1, 'Abs1', 1);
outp(mdl, 'Out7', 7, 'Abs1', 1);

% minmax
addb(mdl, 'simulink/Math Operations/MinMax', 'MM1', 'Function', 'max', 'Inputs', '2');
lnk(mdl, 'Sat1', 1, 'MM1', 1);
lnk(mdl, 'Abs1', 1, 'MM1', 2);
outp(mdl, 'Out8', 8, 'MM1', 1);

% math function exp
addb(mdl, 'simulink/Math Operations/Math Function', 'Exp1', 'Operator', 'exp');
lnk(mdl, 'Sum1', 1, 'Exp1', 1);
outp(mdl, 'Out9', 9, 'Exp1', 1);

% trigonometric functions
addb(mdl, 'simulink/Math Operations/Trigonometric Function', 'Sin1', 'Operator', 'sin');
lnk(mdl, 'In1', 1, 'Sin1', 1);
outp(mdl, 'Out10', 10, 'Sin1', 1);
addb(mdl, 'simulink/Math Operations/Trigonometric Function', 'Atan1', 'Operator', 'atan2');
lnk(mdl, 'In1', 1, 'Atan1', 1);
lnk(mdl, 'In2', 1, 'Atan1', 2);
outp(mdl, 'Out11', 11, 'Atan1', 1);

% rounding fix
addb(mdl, 'simulink/Math Operations/Rounding Function', 'Fix1', 'Operator', 'fix');
lnk(mdl, 'Prod1', 1, 'Fix1', 1);
outp(mdl, 'Out12', 12, 'Fix1', 1);

% unary minus
addb(mdl, 'simulink/Math Operations/Unary Minus', 'Neg1');
lnk(mdl, 'G1', 1, 'Neg1', 1);
outp(mdl, 'Out13', 13, 'Neg1', 1);
end

% -------------------------------------------------------------------------
% model 2: time sources
% -------------------------------------------------------------------------
function build_sources(mdl)
new_system(mdl);
addb(mdl, 'simulink/Sources/Step', 'Step1', 'Time', '0.3', 'Before', '0', 'After', '1.5');
outp(mdl, 'Out1', 1, 'Step1', 1);
addb(mdl, 'simulink/Sources/Sine Wave', 'Sine1', 'Amplitude', '1.2', 'Bias', '0.1', ...
    'Frequency', '2*pi*0.8', 'Phase', 'pi/6', 'SampleTime', '0');
outp(mdl, 'Out2', 2, 'Sine1', 1);
addb(mdl, 'simulink/Sources/Ramp', 'Ramp1', 'slope', '0.8', 'start', '0.2', 'InitialOutput', '0');
outp(mdl, 'Out3', 3, 'Ramp1', 1);
addb(mdl, 'simulink/Sources/Clock', 'Clock1');
outp(mdl, 'Out4', 4, 'Clock1', 1);
addb(mdl, 'simulink/Sources/Constant', 'Const1', 'Value', '[1 2]');
outp(mdl, 'Out5', 5, 'Const1', 1);
addb(mdl, 'simulink/Sources/Pulse Generator', 'Pulse1', 'PulseType', 'Time based', ...
    'Amplitude', '1', 'Period', '0.25', 'PulseWidth', '40', 'PhaseDelay', '0.05');
outp(mdl, 'Out6', 6, 'Pulse1', 1);
addb(mdl, 'simulink/Sources/Digital Clock', 'DClk1', 'SampleTime', '0.05');
outp(mdl, 'Out7', 7, 'DClk1', 1);
addb(mdl, 'simulink/Sources/Ground', 'Gnd1');
outp(mdl, 'Out8', 8, 'Gnd1', 1);
end

% -------------------------------------------------------------------------
% model 3: discrete stateful blocks
% -------------------------------------------------------------------------
function build_discrete(mdl)
new_system(mdl);
inp(mdl, 'In1', 1);

% unit-delay feedback loop y[n] = u[n] - 0.5*y[n-1]
addb(mdl, 'simulink/Math Operations/Sum', 'Sum1', 'Inputs', '++');
lnk(mdl, 'In1', 1, 'Sum1', 1);
addb(mdl, 'simulink/Discrete/Unit Delay', 'UD1', 'InitialCondition', '0.5', 'SampleTime', '0.01');
lnk(mdl, 'Sum1', 1, 'UD1', 1);
addb(mdl, 'simulink/Math Operations/Gain', 'Gfb', 'Gain', '-0.5');
lnk(mdl, 'UD1', 1, 'Gfb', 1);
lnk(mdl, 'Gfb', 1, 'Sum1', 2);
outp(mdl, 'Out1', 1, 'UD1', 1);

% discrete-time integrators (three methods)
addb(mdl, 'simulink/Discrete/Discrete-Time Integrator', 'DI1');
setp([mdl '/DI1'], 'IntegratorMethod', 'Integration: Forward Euler');
setp([mdl '/DI1'], 'InitialCondition', '0.2');
setp([mdl '/DI1'], 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'DI1', 1);
outp(mdl, 'Out2', 2, 'DI1', 1);

addb(mdl, 'simulink/Discrete/Discrete-Time Integrator', 'DI2');
setp([mdl '/DI2'], 'IntegratorMethod', 'Integration: Backward Euler');
setp([mdl '/DI2'], 'InitialCondition', '0');
setp([mdl '/DI2'], 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'DI2', 1);
outp(mdl, 'Out3', 3, 'DI2', 1);

addb(mdl, 'simulink/Discrete/Discrete-Time Integrator', 'DI3');
setp([mdl '/DI3'], 'IntegratorMethod', 'Integration: Trapezoidal');
setp([mdl '/DI3'], 'InitialCondition', '0');
setp([mdl '/DI3'], 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'DI3', 1);
outp(mdl, 'Out4', 4, 'DI3', 1);

% discrete transfer function
addb(mdl, 'simulink/Discrete/Discrete Transfer Fcn', 'DTF1', ...
    'Numerator', '[0.5 0.2]', 'Denominator', '[1 -0.7 0.2]', 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'DTF1', 1);
outp(mdl, 'Out5', 5, 'DTF1', 1);

% discrete filter
addb(mdl, 'simulink/Discrete/Discrete Filter', 'DF1', ...
    'Numerator', '[0.3 0.1]', 'Denominator', '[1 -0.5]', 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'DF1', 1);
outp(mdl, 'Out6', 6, 'DF1', 1);

% delay of 3 samples
addb(mdl, 'simulink/Discrete/Delay', 'Del1', 'DelayLength', '3', ...
    'InitialCondition', '0', 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'Del1', 1);
outp(mdl, 'Out7', 7, 'Del1', 1);

% zero-order hold at base rate
addb(mdl, 'simulink/Discrete/Zero-Order Hold', 'ZOH1', 'SampleTime', '0.01');
lnk(mdl, 'In1', 1, 'ZOH1', 1);
outp(mdl, 'Out8', 8, 'ZOH1', 1);
end

% -------------------------------------------------------------------------
% model 4: continuous blocks (integrated with fixed-step ode1)
% -------------------------------------------------------------------------
function build_cont(mdl)
new_system(mdl);
inp(mdl, 'In1', 1);
inp(mdl, 'In2', 2);

addb(mdl, 'simulink/Continuous/Transfer Fcn', 'TF1', ...
    'Numerator', '[1 0.5]', 'Denominator', '[1 2 3]');
lnk(mdl, 'In1', 1, 'TF1', 1);
outp(mdl, 'Out1', 1, 'TF1', 1);

addb(mdl, 'simulink/Continuous/State-Space', 'SS1', ...
    'A', '[0 1; -4 -1]', 'B', '[0; 1]', 'C', '[1 0; 0 1]', 'D', '[0; 0]');
lnk(mdl, 'In1', 1, 'SS1', 1);
outp(mdl, 'Out2', 2, 'SS1', 1);

addb(mdl, 'simulink/Continuous/Integrator', 'Int1', 'InitialCondition', '0.3');
lnk(mdl, 'In2', 1, 'Int1', 1);
outp(mdl, 'Out3', 3, 'Int1', 1);

addb(mdl, 'simulink/Continuous/Integrator', 'Int2', 'InitialCondition', '0', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', '0.5', 'LowerSaturationLimit', '-0.5');
lnk(mdl, 'In1', 1, 'Int2', 1);
outp(mdl, 'Out4', 4, 'Int2', 1);

addb(mdl, 'simulink/Continuous/Derivative', 'Der1');
lnk(mdl, 'In2', 1, 'Der1', 1);
outp(mdl, 'Out5', 5, 'Der1', 1);

addb(mdl, 'simulink/Continuous/PID Controller', 'PID1', 'Controller', 'PID', ...
    'TimeDomain', 'Continuous-time', 'Form', 'Parallel', ...
    'P', '2', 'I', '3', 'D', '0.5', 'N', '20');
lnk(mdl, 'In1', 1, 'PID1', 1);
outp(mdl, 'Out6', 6, 'PID1', 1);

addb(mdl, 'simulink/Discontinuities/Rate Limiter', 'RL1', ...
    'RisingSlewLimit', '1.5', 'FallingSlewLimit', '-2');
lnk(mdl, 'In1', 1, 'RL1', 1);
outp(mdl, 'Out7', 7, 'RL1', 1);

% proper transfer function (direct feedthrough)
addb(mdl, 'simulink/Continuous/Transfer Fcn', 'TF2', ...
    'Numerator', '[2 1]', 'Denominator', '[1 1]');
lnk(mdl, 'In2', 1, 'TF2', 1);
outp(mdl, 'Out8', 8, 'TF2', 1);
end

% -------------------------------------------------------------------------
% model 5: switching / logic / lookup blocks
% -------------------------------------------------------------------------
function build_logic(mdl)
new_system(mdl);
inp(mdl, 'In1', 1);
inp(mdl, 'In2', 2);

addb(mdl, 'simulink/Sources/Constant', 'C1', 'Value', '1.0');
addb(mdl, 'simulink/Sources/Constant', 'C2', 'Value', '0.4');
addb(mdl, 'simulink/Logic and Bit Operations/Relational Operator', 'Rel1', 'Operator', '>=');
lnk(mdl, 'In1', 1, 'Rel1', 1);
lnk(mdl, 'C1', 1, 'Rel1', 2);
addb(mdl, 'simulink/Signal Attributes/Data Type Conversion', 'DTC1', 'OutDataTypeStr', 'double');
lnk(mdl, 'Rel1', 1, 'DTC1', 1);
outp(mdl, 'Out1', 1, 'DTC1', 1);

addb(mdl, 'simulink/Logic and Bit Operations/Relational Operator', 'Rel2', 'Operator', '<');
lnk(mdl, 'In2', 1, 'Rel2', 1);
lnk(mdl, 'C2', 1, 'Rel2', 2);
addb(mdl, 'simulink/Logic and Bit Operations/Relational Operator', 'Rel3', 'Operator', '>=');
lnk(mdl, 'In2', 1, 'Rel3', 1);
lnk(mdl, 'C2', 1, 'Rel3', 2);

addb(mdl, 'simulink/Logic and Bit Operations/Logical Operator', 'And1', 'Operator', 'AND');
setp([mdl '/And1'], 'Inputs', '2');
lnk(mdl, 'Rel1', 1, 'And1', 1);
lnk(mdl, 'Rel3', 1, 'And1', 2);
addb(mdl, 'simulink/Signal Attributes/Data Type Conversion', 'DTC2', 'OutDataTypeStr', 'double');
lnk(mdl, 'And1', 1, 'DTC2', 1);
outp(mdl, 'Out2', 2, 'DTC2', 1);

addb(mdl, 'simulink/Logic and Bit Operations/Logical Operator', 'Xor1', 'Operator', 'XOR');
setp([mdl '/Xor1'], 'Inputs', '2');
lnk(mdl, 'Rel1', 1, 'Xor1', 1);
lnk(mdl, 'Rel2', 1, 'Xor1', 2);
addb(mdl, 'simulink/Signal Attributes/Data Type Conversion', 'DTC3', 'OutDataTypeStr', 'double');
lnk(mdl, 'Xor1', 1, 'DTC3', 1);
outp(mdl, 'Out3', 3, 'DTC3', 1);

% switch
addb(mdl, 'simulink/Sources/Constant', 'C3', 'Value', '3');
addb(mdl, 'simulink/Sources/Constant', 'C4', 'Value', '-1');
addb(mdl, 'simulink/Signal Routing/Switch', 'Sw1', 'Criteria', 'u2 >= Threshold', ...
    'Threshold', '0.5');
lnk(mdl, 'C3', 1, 'Sw1', 1);
lnk(mdl, 'In1', 1, 'Sw1', 2);
lnk(mdl, 'C4', 1, 'Sw1', 3);
outp(mdl, 'Out4', 4, 'Sw1', 1);

% multiport switch: port 1 = control, ports 2..4 = data
addb(mdl, 'simulink/Sources/Constant', 'C5', 'Value', '10');
addb(mdl, 'simulink/Sources/Constant', 'C6', 'Value', '20');
addb(mdl, 'simulink/Sources/Constant', 'C7', 'Value', '30');
addb(mdl, 'simulink/Signal Routing/Multiport Switch', 'MPS1');
setp([mdl '/MPS1'], 'Inputs', '3');
addb(mdl, 'simulink/Math Operations/Gain', 'GCtl', 'Gain', '1.2');
addb(mdl, 'simulink/Math Operations/Bias', 'BCtl', 'Bias', '0.4');
lnk(mdl, 'In1', 1, 'GCtl', 1);
lnk(mdl, 'GCtl', 1, 'BCtl', 1);
lnk(mdl, 'BCtl', 1, 'MPS1', 1);
lnk(mdl, 'C5', 1, 'MPS1', 2);
lnk(mdl, 'C6', 1, 'MPS1', 3);
lnk(mdl, 'C7', 1, 'MPS1', 4);
outp(mdl, 'Out5', 5, 'MPS1', 1);

% manual switch
addb(mdl, 'simulink/Signal Routing/Manual Switch', 'Man1', 'Sw', '0');
lnk(mdl, 'In1', 1, 'Man1', 1);
lnk(mdl, 'In2', 1, 'Man1', 2);
outp(mdl, 'Out6', 6, 'Man1', 1);

% selector
addb(mdl, 'simulink/Sources/Constant', 'C8', 'Value', '5');
addb(mdl, 'simulink/Signal Routing/Mux', 'MuxS', 'Inputs', '3');
lnk(mdl, 'In1', 1, 'MuxS', 1);
lnk(mdl, 'In2', 1, 'MuxS', 2);
lnk(mdl, 'C8', 1, 'MuxS', 3);
addb(mdl, 'simulink/Signal Routing/Selector', 'Sel1');
setp([mdl '/Sel1'], 'IndexMode', 'One-based');
setp([mdl '/Sel1'], 'IndexOptions', 'Index vector (dialog)');
setp([mdl '/Sel1'], 'Indices', '[1 3]');
lnk(mdl, 'MuxS', 1, 'Sel1', 1);
outp(mdl, 'Out7', 7, 'Sel1', 1);

% lookup tables
addb(mdl, 'simulink/Lookup Tables/1-D Lookup Table', 'LUT1', ...
    'Table', '[0 1 4 9]', 'BreakpointsForDimension1', '[0 1 2 3]', ...
    'ExtrapMethod', 'Clip');
lnk(mdl, 'In1', 1, 'LUT1', 1);
outp(mdl, 'Out8', 8, 'LUT1', 1);

addb(mdl, 'simulink/Math Operations/Gain', 'G2x', 'Gain', '2');
lnk(mdl, 'In1', 1, 'G2x', 1);
addb(mdl, 'simulink/Lookup Tables/1-D Lookup Table', 'LUT2', ...
    'Table', '[0 1 4 9]', 'BreakpointsForDimension1', '[0 1 2 3]', ...
    'ExtrapMethod', 'Linear');
lnk(mdl, 'G2x', 1, 'LUT2', 1);
outp(mdl, 'Out9', 9, 'LUT2', 1);

% dead zone
addb(mdl, 'simulink/Discontinuities/Dead Zone', 'DZ1', ...
    'LowerValue', '0.5', 'UpperValue', '1');
lnk(mdl, 'In1', 1, 'DZ1', 1);
outp(mdl, 'Out10', 10, 'DZ1', 1);

% mux -> demux
addb(mdl, 'simulink/Signal Routing/Mux', 'Mux2', 'Inputs', '2');
lnk(mdl, 'In1', 1, 'Mux2', 1);
lnk(mdl, 'In2', 1, 'Mux2', 2);
addb(mdl, 'simulink/Signal Routing/Demux', 'Dem2', 'Outputs', '2');
lnk(mdl, 'Mux2', 1, 'Dem2', 1);
outp(mdl, 'Out11', 11, 'Dem2', 1);
outp(mdl, 'Out12', 12, 'Dem2', 2);

% goto / from
addb(mdl, 'simulink/Signal Routing/Goto', 'G1', 'GotoTag', 'A');
lnk(mdl, 'In1', 1, 'G1', 1);
addb(mdl, 'simulink/Signal Routing/From', 'F1', 'GotoTag', 'A');
addb(mdl, 'simulink/Math Operations/Bias', 'Bias2', 'Bias', '0.1');
lnk(mdl, 'F1', 1, 'Bias2', 1);
outp(mdl, 'Out13', 13, 'Bias2', 1);

% constant -> signal passthrough -> out
addb(mdl, 'simulink/Signal Attributes/Signal Specification', 'SigSpec1');
lnk(mdl, 'In2', 1, 'SigSpec1', 1);
outp(mdl, 'Out14', 14, 'SigSpec1', 1);
end

% -------------------------------------------------------------------------
% model 6: realistic controller + plant with nested subsystems
% -------------------------------------------------------------------------
function build_ctrl(mdl)
new_system(mdl);
inp(mdl, 'r_in', 1);
inp(mdl, 'd_in', 2);

% root: disturbance tag
addb(mdl, 'simulink/Signal Routing/Goto', 'Gdist', 'GotoTag', 'dist', 'TagVisibility', 'global');
lnk(mdl, 'd_in', 1, 'Gdist', 1);

% ---- Controller subsystem -------------------------------------------------
mksub(mdl, 'Controller');
inp(mdl, 'Controller/ref', 1);
inp(mdl, 'Controller/meas', 2);
addb(mdl, 'simulink/Sinks/Out1', 'Controller/u', 'Port', '1');
addb(mdl, 'simulink/Math Operations/Sum', 'Controller/e', 'Inputs', '+-');
lnk(mdl, 'Controller/ref', 1, 'Controller/e', 1);
lnk(mdl, 'Controller/meas', 1, 'Controller/e', 2);
% nested inner subsystem: gain 2
mksub(mdl, 'Controller/Inner');
inp(mdl, 'Controller/Inner/x', 1);
addb(mdl, 'simulink/Sinks/Out1', 'Controller/Inner/y', 'Port', '1');
addb(mdl, 'simulink/Math Operations/Gain', 'Controller/Inner/K', 'Gain', '2');
lnk(mdl, 'Controller/Inner/x', 1, 'Controller/Inner/K', 1);
lnk(mdl, 'Controller/Inner/K', 1, 'Controller/Inner/y', 1);
lnk(mdl, 'Controller/e', 1, 'Controller/Inner', 1);
addb(mdl, 'simulink/Signal Routing/From', 'Controller/Fdist', 'GotoTag', 'dist');
addb(mdl, 'simulink/Math Operations/Sum', 'Controller/s2', 'Inputs', '++');
lnk(mdl, 'Controller/Inner', 1, 'Controller/s2', 1);
lnk(mdl, 'Controller/Fdist', 1, 'Controller/s2', 2);
addb(mdl, 'simulink/Discontinuities/Saturation', 'Controller/sat', ...
    'UpperLimit', '10', 'LowerLimit', '-10');
lnk(mdl, 'Controller/s2', 1, 'Controller/sat', 1);
lnk(mdl, 'Controller/sat', 1, 'Controller/u', 1);
% a scope as pure sink
addb(mdl, 'simulink/Sinks/Scope', 'Controller/sc', 'NumInputPorts', '1');
lnk(mdl, 'Controller/s2', 1, 'Controller/sc', 1);

% ---- plant ---------------------------------------------------------------
addb(mdl, 'simulink/Math Operations/Sum', 'splant', 'Inputs', '+-');
addb(mdl, 'simulink/Math Operations/Gain', 'Gd', 'Gain', '0.1');
lnk(mdl, 'd_in', 1, 'Gd', 1);
lnk(mdl, 'Gd', 1, 'splant', 2);
lnk(mdl, 'Controller', 1, 'splant', 1);
addb(mdl, 'simulink/Continuous/Transfer Fcn', 'Plant', ...
    'Numerator', '[1]', 'Denominator', '[0.5 1]');
lnk(mdl, 'splant', 1, 'Plant', 1);
outp(mdl, 'y', 1, 'Plant', 1);
lnk(mdl, 'Plant', 1, 'Controller', 2);
lnk(mdl, 'r_in', 1, 'Controller', 1);

% measurement filter branch
addb(mdl, 'simulink/Discrete/Discrete Filter', 'Mfilt', ...
    'Numerator', '[0.2 0.1]', 'Denominator', '[1 -0.8]', 'SampleTime', '0.01');
lnk(mdl, 'Plant', 1, 'Mfilt', 1);
outp(mdl, 'yf', 2, 'Mfilt', 1);

% muxed monitoring signal
addb(mdl, 'simulink/Signal Routing/Mux', 'Mmon', 'Inputs', '2');
lnk(mdl, 'r_in', 1, 'Mmon', 1);
lnk(mdl, 'Plant', 1, 'Mmon', 2);
outp(mdl, 'ymon', 3, 'Mmon', 1);
end

% -------------------------------------------------------------------------
% model 7: hierarchy + local goto/from + sinks
% -------------------------------------------------------------------------
function build_subsys(mdl)
new_system(mdl);
inp(mdl, 'In1', 1);
inp(mdl, 'In2', 2);

mksub(mdl, 'Stage');
inp(mdl, 'Stage/a', 1);
inp(mdl, 'Stage/b', 2);
addb(mdl, 'simulink/Sinks/Out1', 'Stage/y1', 'Port', '1');
addb(mdl, 'simulink/Sinks/Out1', 'Stage/y2', 'Port', '2');
addb(mdl, 'simulink/Math Operations/Sum', 'Stage/d', 'Inputs', '+-');
lnk(mdl, 'Stage/a', 1, 'Stage/d', 1);
lnk(mdl, 'Stage/b', 1, 'Stage/d', 2);

mksub(mdl, 'Stage/Inner');
inp(mdl, 'Stage/Inner/i', 1);
addb(mdl, 'simulink/Sinks/Out1', 'Stage/Inner/o', 'Port', '1');
addb(mdl, 'simulink/Math Operations/Gain', 'Stage/Inner/G3', 'Gain', '3');
lnk(mdl, 'Stage/Inner/i', 1, 'Stage/Inner/G3', 1);
addb(mdl, 'simulink/Discontinuities/Saturation', 'Stage/Inner/S', ...
    'UpperLimit', '2', 'LowerLimit', '-2');
lnk(mdl, 'Stage/Inner/G3', 1, 'Stage/Inner/S', 1);
lnk(mdl, 'Stage/Inner/S', 1, 'Stage/Inner/o', 1);

lnk(mdl, 'Stage/d', 1, 'Stage/Inner', 1);
lnk(mdl, 'Stage/Inner', 1, 'Stage/y1', 1);

addb(mdl, 'simulink/Signal Routing/Goto', 'Stage/Gloc', 'GotoTag', 'loc');
lnk(mdl, 'Stage/Inner', 1, 'Stage/Gloc', 1);
addb(mdl, 'simulink/Signal Routing/From', 'Stage/Floc', 'GotoTag', 'loc');
addb(mdl, 'simulink/Math Operations/Bias', 'Stage/B1', 'Bias', '1');
lnk(mdl, 'Stage/Floc', 1, 'Stage/B1', 1);
lnk(mdl, 'Stage/B1', 1, 'Stage/y2', 1);

addb(mdl, 'simulink/Sinks/Scope', 'Stage/Sc1', 'NumInputPorts', '1');
lnk(mdl, 'Stage/d', 1, 'Stage/Sc1', 1);
addb(mdl, 'simulink/Sinks/Terminator', 'Stage/Term1');
lnk(mdl, 'Stage/d', 1, 'Stage/Term1', 1);

lnk(mdl, 'In1', 1, 'Stage', 1);
lnk(mdl, 'In2', 1, 'Stage', 2);
outp(mdl, 'Out1', 1, 'Stage', 1);
outp(mdl, 'Out2', 2, 'Stage', 2);
addb(mdl, 'simulink/Math Operations/Abs', 'Abs2');
lnk(mdl, 'In1', 1, 'Abs2', 1);
outp(mdl, 'Out3', 3, 'Abs2', 1);
end

function build_enable(mdl)
% Three Enabled Subsystems driven by one pulse:
%   ES1: stateless Gain 2        -> output held while disabled
%   ES2: UnitDelay accumulator   -> state held while disabled, resumes later
%   ES3: direct In1 -> Out1 wire -> output held while disabled
new_system(mdl);
addb(mdl, 'simulink/Sources/Constant', 'U', 'Value', '1');
addb(mdl, 'simulink/Sources/Pulse Generator', 'EN', 'PulseType', 'Time based', ...
    'Period', '0.1', 'PulseWidth', '40', 'PhaseDelay', '0.03', 'SampleTime', '0.01');
for i = 1:3
    name = sprintf('ES%d', i);
    addb(mdl, 'simulink/Ports & Subsystems/Enabled Subsystem', name);
    clear_children([mdl '/' name]);
end

inp(mdl, 'ES1/In1', 1);
addb(mdl, 'simulink/Math Operations/Gain', 'ES1/G', 'Gain', '2');
addb(mdl, 'simulink/Sinks/Out1', 'ES1/Out1', 'Port', '1');
lnk(mdl, 'ES1/In1', 1, 'ES1/G', 1);
lnk(mdl, 'ES1/G', 1, 'ES1/Out1', 1);

inp(mdl, 'ES2/In1', 1);
addb(mdl, 'simulink/Math Operations/Sum', 'ES2/S', 'Inputs', '++');
addb(mdl, 'simulink/Discrete/Unit Delay', 'ES2/UD', 'InitialCondition', '0');
addb(mdl, 'simulink/Sinks/Out1', 'ES2/Out1', 'Port', '1');
lnk(mdl, 'ES2/In1', 1, 'ES2/S', 1);
lnk(mdl, 'ES2/UD', 1, 'ES2/S', 2);
lnk(mdl, 'ES2/S', 1, 'ES2/UD', 1);
lnk(mdl, 'ES2/UD', 1, 'ES2/Out1', 1);

inp(mdl, 'ES3/In1', 1);
addb(mdl, 'simulink/Sinks/Out1', 'ES3/Out1', 'Port', '1');
lnk(mdl, 'ES3/In1', 1, 'ES3/Out1', 1);

outp(mdl, 'Y1', 1, 'ES1', 1);
outp(mdl, 'Y2', 2, 'ES2', 1);
outp(mdl, 'Y3', 3, 'ES3', 1);
for i = 1:3
    name = sprintf('ES%d', i);
    lnk(mdl, 'U', 1, name, 1);
    enable_in(mdl, 'EN', 1, name);
end
end

function enable_in(mdl, src, sport, subsys)
hs = get_param([mdl '/' src], 'PortHandles');
hd = get_param([mdl '/' subsys], 'PortHandles');
add_line(mdl, hs.Outport(sport), hd.Enable);
end

function clear_children(subsys)
kids = find_system(subsys, 'SearchDepth', 1, 'LookUnderMasks', 'all');
for i = 1:numel(kids)
    if strcmp(kids{i}, subsys)
        continue;
    end
    if ~strcmp(get_param(kids{i}, 'BlockType'), 'EnablePort')
        delete_block(kids{i});
    end
end
end

function build_while(mdl)
% While Iterator subsystems:
%   WS1: bias condition (3 - UD) with ShowIterationPort on, MaxIters 10, IC=1
%   WS2: cond=1, MaxIters 2, IC pulse (1 then 0) -> state held after IC drops
%   WS3: do-while, cond=0, MaxIters 3 -> one iteration per step
new_system(mdl);
addb(mdl, 'simulink/Sources/Constant', 'U', 'Value', '1');
addb(mdl, 'simulink/Sources/Constant', 'IC1', 'Value', '1');
addb(mdl, 'simulink/Sources/Step', 'ICs', 'Time', '0.015', 'Before', '1', 'After', '0');
for k = 1:3
    addb(mdl, 'simulink/Ports & Subsystems/While Iterator Subsystem', sprintf('WS%d', k));
end
set_param([mdl '/WS1/While Iterator'], 'MaxIters', '10', 'WhileBlockType', 'while', ...
    'ShowIterationPort', 'on', 'OutputDataType', 'double');
set_param([mdl '/WS2/While Iterator'], 'MaxIters', '2', 'WhileBlockType', 'while');
set_param([mdl '/WS3/While Iterator'], 'MaxIters', '3', 'WhileBlockType', 'do-while');

% ---- WS1 ----
clear_lines([mdl '/WS1']);
addb(mdl, 'simulink/Math Operations/Sum', 'WS1/S', 'Inputs', '++');
addb(mdl, 'simulink/Discrete/Unit Delay', 'WS1/UD', 'InitialCondition', '0');
addb(mdl, 'simulink/Math Operations/Gain', 'WS1/Gn', 'Gain', '-1');
addb(mdl, 'simulink/Math Operations/Bias', 'WS1/B', 'Bias', '3');
% WS1/Out1 comes from the library template (Port 1)
addb(mdl, 'simulink/Sinks/Out1', 'WS1/Out2', 'Port', '2');
lnk(mdl, 'WS1/In1', 1, 'WS1/S', 1);
lnk(mdl, 'WS1/UD', 1, 'WS1/S', 2);
lnk(mdl, 'WS1/S', 1, 'WS1/UD', 1);
lnk(mdl, 'WS1/UD', 1, 'WS1/Out1', 1);
lnk(mdl, 'WS1/UD', 1, 'WS1/Gn', 1);
lnk(mdl, 'WS1/Gn', 1, 'WS1/B', 1);
lnk(mdl, 'WS1/B', 1, 'WS1/While Iterator', 1);
lnk(mdl, 'WS1/IC', 1, 'WS1/While Iterator', 2);
lnk(mdl, 'WS1/While Iterator', 1, 'WS1/Out2', 1);

% ---- WS2 ----
clear_lines([mdl '/WS2']);
addb(mdl, 'simulink/Sources/Constant', 'WS2/C1', 'Value', '1');
addb(mdl, 'simulink/Math Operations/Sum', 'WS2/S', 'Inputs', '++');
addb(mdl, 'simulink/Discrete/Unit Delay', 'WS2/UD', 'InitialCondition', '0');
% WS2/Out1 comes from the library template (Port 1)
lnk(mdl, 'WS2/In1', 1, 'WS2/S', 1);
lnk(mdl, 'WS2/UD', 1, 'WS2/S', 2);
lnk(mdl, 'WS2/S', 1, 'WS2/UD', 1);
lnk(mdl, 'WS2/UD', 1, 'WS2/Out1', 1);
lnk(mdl, 'WS2/C1', 1, 'WS2/While Iterator', 1);
lnk(mdl, 'WS2/IC', 1, 'WS2/While Iterator', 2);

% ---- WS3 (do-while, IC unused) ----
clear_lines([mdl '/WS3']);
addb(mdl, 'simulink/Sources/Constant', 'WS3/C0', 'Value', '0');
addb(mdl, 'simulink/Math Operations/Sum', 'WS3/S', 'Inputs', '++');
addb(mdl, 'simulink/Discrete/Unit Delay', 'WS3/UD', 'InitialCondition', '0');
% WS3/Out1 comes from the library template (Port 1)
lnk(mdl, 'WS3/In1', 1, 'WS3/S', 1);
lnk(mdl, 'WS3/UD', 1, 'WS3/S', 2);
lnk(mdl, 'WS3/S', 1, 'WS3/UD', 1);
lnk(mdl, 'WS3/UD', 1, 'WS3/Out1', 1);
lnk(mdl, 'WS3/C0', 1, 'WS3/While Iterator', 1);

% ---- root wiring ----
outp(mdl, 'Y1', 1, 'WS1', 1);
outp(mdl, 'Y2', 2, 'WS2', 1);
outp(mdl, 'Y3', 3, 'WS3', 1);
outp(mdl, 'Y4', 4, 'WS1', 2);
lnk(mdl, 'U', 1, 'WS1', 1);
lnk(mdl, 'IC1', 1, 'WS1', 2);
lnk(mdl, 'U', 1, 'WS2', 1);
lnk(mdl, 'ICs', 1, 'WS2', 2);
lnk(mdl, 'U', 1, 'WS3', 1);
end

function clear_lines(subsys)
lines = find_system(subsys, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
for i = 1:numel(lines)
    delete_line(lines(i));
end
end

function build_misc(mdl)
% Compare To Constant, Saturation Dynamic, Discrete Derivative and Data Store blocks.
new_system(mdl);

% ---- Compare To Constant ----
addb(mdl, 'simulink/Sources/Ramp', 'Rmp1', 'slope', '50', 'start', '0');
addb(mdl, 'simulink/Logic and Bit Operations/Compare To Constant', 'CTC', ...
    'relop', '>', 'const', '3');
addb(mdl, 'simulink/Signal Attributes/Data Type Conversion', 'DTC1', 'OutDataTypeStr', 'double');
outp(mdl, 'Y1', 1, 'DTC1', 1);
lnk(mdl, 'Rmp1', 1, 'CTC', 1);
lnk(mdl, 'CTC', 1, 'DTC1', 1);

% ---- Saturation Dynamic (u, up, lo) ----
addb(mdl, 'simulink/Sources/Ramp', 'Rmp2', 'slope', '50', 'start', '0', 'InitialOutput', '-1.5');
addb(mdl, 'simulink/Sources/Constant', 'UP', 'Value', '2');
addb(mdl, 'simulink/Sources/Constant', 'LO', 'Value', '-1');
addb(mdl, 'simulink/Discontinuities/Saturation Dynamic', 'SATD');
outp(mdl, 'Y2', 2, 'SATD', 1);
lnk(mdl, 'UP', 1, 'SATD', 1);
lnk(mdl, 'Rmp2', 1, 'SATD', 2);
lnk(mdl, 'LO', 1, 'SATD', 3);

% ---- Discrete Derivative ----
addb(mdl, 'simulink/Sources/Step', 'Stp', 'Time', '0.02', 'Before', '0', 'After', '1');
addb(mdl, 'simulink/Discrete/Discrete Derivative', 'DD');
outp(mdl, 'Y3', 3, 'DD', 1);
lnk(mdl, 'Stp', 1, 'DD', 1);

% ---- local data store A: write then read in the same step ----
addb(mdl, 'simulink/Sources/Constant', 'K2', 'Value', '2');
addb(mdl, 'simulink/Signal Routing/Data Store Memory', 'MemA', 'DataStoreName', 'A');
addb(mdl, 'simulink/Signal Routing/Data Store Write', 'WA', 'DataStoreName', 'A');
addb(mdl, 'simulink/Signal Routing/Data Store Read', 'RA', 'DataStoreName', 'A');
outp(mdl, 'Y4', 4, 'RA', 1);
lnk(mdl, 'K2', 1, 'WA', 1);

% ---- local data store B: read -> +1 -> write (read-modify-write) ----
addb(mdl, 'simulink/Signal Routing/Data Store Memory', 'MemB', 'DataStoreName', 'B');
addb(mdl, 'simulink/Signal Routing/Data Store Read', 'RB', 'DataStoreName', 'B');
addb(mdl, 'simulink/Sources/Constant', 'K1', 'Value', '1');
addb(mdl, 'simulink/Math Operations/Sum', 'SumB', 'Inputs', '++');
addb(mdl, 'simulink/Signal Routing/Data Store Write', 'WB', 'DataStoreName', 'B');
outp(mdl, 'Y5', 5, 'RB', 1);
lnk(mdl, 'RB', 1, 'SumB', 1);
lnk(mdl, 'K1', 1, 'SumB', 2);
lnk(mdl, 'SumB', 1, 'WB', 1);
end

function build_dsloop(mdl)
% Feedback loops through data stores (Simulink runs them without reporting
% an algebraic loop; the first store of a cycle stays write-first while the
% others read the previous-step value):
%   A <- Read B + 1 ; B <- Read A + 1             (two-store cycle)
%   C <- Read D + 1 ; D <- Read E + 1 ;
%   E <- Read C + 1 ; F <- 5 (write-first sibling) (three-store cycle)
new_system(mdl);
stores = {'A','B','C','D','E','F'};
for k = 1:numel(stores)
    nm = stores{k};
    addb(mdl, 'simulink/Signal Routing/Data Store Memory', ['M' nm], ...
        'DataStoreName', nm, 'InitialValue', '0');
    addb(mdl, 'simulink/Signal Routing/Data Store Read', ['R' nm], 'DataStoreName', nm);
    addb(mdl, 'simulink/Signal Routing/Data Store Write', ['W' nm], 'DataStoreName', nm);
end
addb(mdl, 'simulink/Sources/Constant', 'U', 'Value', '1');
addb(mdl, 'simulink/Sources/Constant', 'V', 'Value', '5');
lnames = {'A','B','C','D','E'};
srcnames = {'B','A','D','E','C'};
for k = 1:numel(lnames)
    nm = lnames{k};
    addb(mdl, 'simulink/Math Operations/Sum', ['S' nm], 'Inputs', '++');
    lnk(mdl, ['R' srcnames{k}], 1, ['S' nm], 1);
    lnk(mdl, 'U', 1, ['S' nm], 2);
    lnk(mdl, ['S' nm], 1, ['W' nm], 1);
end
lnk(mdl, 'V', 1, 'WF', 1);
outp(mdl, 'Y1', 1, 'RA', 1);
outp(mdl, 'Y2', 2, 'RB', 1);
outp(mdl, 'Y3', 3, 'RC', 1);
outp(mdl, 'Y4', 4, 'RD', 1);
outp(mdl, 'Y5', 5, 'RE', 1);
outp(mdl, 'Y6', 6, 'RF', 1);
end
