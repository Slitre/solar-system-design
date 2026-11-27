clc;

%% ELEC4123 - DUAL-LOAD SOLAR CONVERTER MEASUREMENT SCRIPT
% MATLAB R2025a / Simulink
%
% One PV Array supplying two converters simultaneously
% Load 1: Two-switch buck-boost (Fixed 10V / MPPT)
% Load 2: Buck converter (Fixed 5V)
%
% To Workspace blocks must use Timeseries format.
% SimulationOutput object: out

%% 1. USER SETTINGS

Rload1 = 50;             % Load 1 resistance (ohms)
Rload2 = 1000;            % Load 2 resistance (ohms)
irradiance = 1000;       % W/m^2; final irradiance for step tests
mode = 'MPPT';           % 'FIXED' or 'MPPT'

Vref1 = 10;              % Load 1 fixed reference (V)
Vref2 = 5;               % Load 2 reference (V)

window = 1;              % Final steady-state measurement window (s)
settlingBand1 = 0.02 * abs(Vref1);  % 2% of 10 V = 0.2 V
settlingBand2 = 0.02 * abs(Vref2);  % 2% of 5 V = 0.1 V
settlingLimit = 4;       % Maximum settling time (s)

voltageLimit = 25;       % Maximum permitted terminal voltage (V)
pvRippleLimit = 0.04;    % PV current ripple, A p-p (check assignment)
outRippleLimit = 0.4;    % Output voltage ripple, V p-p (+/-0.2 V)

%% 2. CHECK SIMULATION OUTPUT

assert(exist('out','var') == 1, ...
    'Simulation output "out" was not found.');

availableSignals = out.who;

if ismember('Vout_L1', availableSignals)
    nameVout1 = 'Vout_L1';
else
    nameVout1 = 'Vout';
end

requiredSignals = {'Vpv','Ipv',nameVout1,'Vout_L2'};

for k = 1:numel(requiredSignals)
    assert(ismember(requiredSignals{k},availableSignals), ...
        'Missing out.%s. Check To Workspace blocks.', ...
        requiredSignals{k});
end

%% 3. EXTRACT AND ALIGN SIGNALS

Vpv = out.get('Vpv');
t = Vpv.Time(:);

vpv = alignSignal(Vpv,t);
ipv = alignSignal(out.get('Ipv'),t);
vout1 = alignSignal(out.get(nameVout1),t);
vout2 = alignSignal(out.get('Vout_L2'),t);

assert(all(isfinite(vpv)), 'PV voltage contains NaN or Inf.');
assert(all(isfinite(ipv)), 'PV current contains NaN or Inf.');
assert(all(isfinite(vout1)), 'Load 1 voltage contains NaN or Inf.');
assert(all(isfinite(vout2)), 'Load 2 voltage contains NaN or Inf.');

%% 4. STEADY-STATE WINDOW

tEnd = t(end);
tStart = max(t(1),tEnd-window);
idx = t >= tStart;

assert(nnz(idx)>=2, 'Not enough samples in steady-state window.');

%% 5. PV INPUT MEASUREMENTS

ppv = vpv .* ipv;
avgVpv = mean(vpv(idx));
avgIpv = mean(ipv(idx));
avgPpv = mean(ppv(idx));
maxPpv = max(ppv(idx));

pvCurrentRipple = max(ipv(idx))-min(ipv(idx));
pvVoltageRipple = max(vpv(idx))-min(vpv(idx));
maxVpv = max(vpv);
minVpv = min(vpv);

%% 6. LOAD 1 MEASUREMENTS

iout1 = vout1 ./ Rload1;
pout1 = (vout1.^2) ./ Rload1;

avgVout1 = mean(vout1(idx));
avgIout1 = mean(iout1(idx));
avgPout1 = mean(pout1(idx));

rippleVout1 = max(vout1(idx))-min(vout1(idx));
maxVout1 = max(vout1);
minVout1 = min(vout1);

%% 7. LOAD 2 MEASUREMENTS

iout2 = vout2 ./ Rload2;
pout2 = (vout2.^2) ./ Rload2;

avgVout2 = mean(vout2(idx));
avgIout2 = mean(iout2(idx));
avgPout2 = mean(pout2(idx));

rippleVout2 = max(vout2(idx))-min(vout2(idx));
maxVout2 = max(vout2);
minVout2 = min(vout2);

%% 8. COMBINED POWER MEASUREMENTS

poutTotal = pout1 + pout2;
avgPoutTotal = mean(poutTotal(idx));

if avgPpv > 0
    efficiency = 100*avgPoutTotal/avgPpv;
else
    efficiency = NaN;
end

%% 9. OPTIONAL INDUCTOR CURRENTS

hasIL1 = ismember('IL',availableSignals);
hasIL2 = ismember('IL2',availableSignals);

if hasIL1
    il1 = alignSignal(out.get('IL'),t);
    avgIL1 = mean(il1(idx));
    rippleIL1 = max(il1(idx))-min(il1(idx));
    maxIL1 = max(il1);
end

if hasIL2
    il2 = alignSignal(out.get('IL2'),t);
    avgIL2 = mean(il2(idx));
    rippleIL2 = max(il2(idx))-min(il2(idx));
    maxIL2 = max(il2);
end

%% 10. DUTY CYCLE

if strcmpi(mode,'FIXED')
    dutyName = 'Duty_PI';
else
    dutyName = 'Duty_MPPT';
end

if ~ismember(dutyName,availableSignals) && ismember('Duty',availableSignals)
    dutyName = 'Duty';
end

hasDuty = ismember(dutyName,availableSignals);

if hasDuty
    Duty = out.get(dutyName);
    duty = alignSignal(Duty,t,'previous');
    avgDuty = mean(duty(idx));
    finalDuty = duty(end);
    minDuty = min(duty(idx));
    maxDuty = max(duty(idx));
end

%% 11. SETTLING TIME
% Conventional 2% band relative to the voltage reference.
% Last exit from the band determines permanent settling time.
% For irradiance steps, time here is absolute; calculate recovery
% relative to the disturbance time separately.

settlingTime1 = NaN;

if strcmpi(mode,'FIXED')
    outside1 = abs(vout1-Vref1)>settlingBand1;
    lastOutside1 = find(outside1,1,'last');
    if isempty(lastOutside1)
        settlingTime1 = t(1);
    elseif lastOutside1 < numel(t)
        settlingTime1 = t(lastOutside1+1);
    end
end

settlingTime2 = NaN;
outside2 = abs(vout2-Vref2)>settlingBand2;
lastOutside2 = find(outside2,1,'last');

if isempty(lastOutside2)
    settlingTime2 = t(1);
elseif lastOutside2 < numel(t)
    settlingTime2 = t(lastOutside2+1);
end

%% 12. PRINT RESULTS

fprintf('\n');
fprintf('==============================================\n');
fprintf('       ELEC4123 DUAL-LOAD MEASUREMENTS\n');
fprintf('==============================================\n');

fprintf('Operating mode: %s\n',upper(mode));
fprintf('Irradiance: %.1f W/m^2\n',irradiance);
fprintf('Load 1 resistance: %.1f ohms\n',Rload1);
fprintf('Load 2 resistance: %.1f ohms\n',Rload2);
fprintf('Simulation duration: %.3f s\n',tEnd);
fprintf('Measurement window: %.3f to %.3f s\n',tStart,tEnd);

fprintf('\n------------- PV INPUT -----------------\n');
fprintf('Average PV voltage:       %.6f V\n',avgVpv);
fprintf('Average PV current:       %.6f A\n',avgIpv);
fprintf('Average PV power:         %.6f W\n',avgPpv);
fprintf('Maximum PV power:         %.6f W\n',maxPpv);
fprintf('PV current ripple:        %.6f A p-p\n',pvCurrentRipple);
fprintf('PV voltage ripple:        %.6f V p-p\n',pvVoltageRipple);
fprintf('Maximum PV voltage:       %.6f V\n',maxVpv);
fprintf('Minimum PV voltage:       %.6f V\n',minVpv);

fprintf('\n------------- LOAD 1 -------------------\n');
fprintf('Average output voltage:   %.6f V\n',avgVout1);
fprintf('Average output current:   %.6f A\n',avgIout1);
fprintf('Average load power:       %.6f W\n',avgPout1);
fprintf('Output voltage ripple:    %.6f V p-p\n',rippleVout1);
fprintf('Maximum output voltage:   %.6f V\n',maxVout1);
fprintf('Minimum output voltage:   %.6f V\n',minVout1);

fprintf('\n------------- LOAD 2 -------------------\n');
fprintf('Average output voltage:   %.6f V\n',avgVout2);
fprintf('Average output current:   %.6f A\n',avgIout2);
fprintf('Average load power:       %.6f W\n',avgPout2);
fprintf('Output voltage ripple:    %.6f V p-p\n',rippleVout2);
fprintf('Maximum output voltage:   %.6f V\n',maxVout2);
fprintf('Minimum output voltage:   %.6f V\n',minVout2);

fprintf('\n------------- TOTAL POWER --------------\n');
fprintf('PV input power:           %.6f W\n',avgPpv);
fprintf('Load 1 output power:      %.6f W\n',avgPout1);
fprintf('Load 2 output power:      %.6f W\n',avgPout2);
fprintf('Combined output power:    %.6f W\n',avgPoutTotal);
fprintf('Input-to-output ratio:    %.2f %%\n',efficiency);

if efficiency > 100
    fprintf('WARNING: Output power exceeds PV input power.\n');
    fprintf('Check stored energy, signs, and measurement window.\n');
end

if hasIL1
    fprintf('\n------------- LOAD 1 INDUCTOR ----------\n');
    fprintf('Average current:          %.6f A\n',avgIL1);
    fprintf('Current ripple:           %.6f A p-p\n',rippleIL1);
    fprintf('Maximum current:          %.6f A\n',maxIL1);
end

if hasIL2
    fprintf('\n------------- LOAD 2 INDUCTOR ----------\n');
    fprintf('Average current:          %.6f A\n',avgIL2);
    fprintf('Current ripple:           %.6f A p-p\n',rippleIL2);
    fprintf('Maximum current:          %.6f A\n',maxIL2);
end

if hasDuty
    fprintf('\n------------- PWM DUTY -----------------\n');
    fprintf('Duty signal:              %s\n',dutyName);
    fprintf('Average duty cycle:       %.6f\n',avgDuty);
    fprintf('Final duty cycle:         %.6f\n',finalDuty);
    fprintf('Minimum duty cycle:       %.6f\n',minDuty);
    fprintf('Maximum duty cycle:       %.6f\n',maxDuty);
end

fprintf('\n------------- REGULATION ---------------\n');

if strcmpi(mode,'FIXED')
    fprintf('Load 1 reference:         %.3f V\n',Vref1);
    if isnan(settlingTime1)
        fprintf('Load 1 settling time:     NOT SETTLED\n');
    else
        fprintf('Load 1 settling time:     %.6f s\n',settlingTime1);
    end
end

fprintf('Load 2 reference:         %.3f V\n',Vref2);
if isnan(settlingTime2)
    fprintf('Load 2 settling time:     NOT SETTLED\n');
else
    fprintf('Load 2 settling time:     %.6f s\n',settlingTime2);
end

%% 13. SPECIFICATION CHECKS

fprintf('\n========== SPECIFICATION CHECKS ==============\n');
printCheck('PV current ripple',pvCurrentRipple<=pvRippleLimit);
printCheck('Load 1 voltage ripple',rippleVout1<=outRippleLimit);
printCheck('Load 2 voltage ripple',rippleVout2<=outRippleLimit);
printCheck('PV terminal voltage',max(abs(vpv))<=voltageLimit);
printCheck('Load 1 voltage limit',max(abs(vout1))<=voltageLimit);
printCheck('Load 2 voltage limit',max(abs(vout2))<=voltageLimit);

if strcmpi(mode,'FIXED')
    printCheck('Load 1 10 V regulation',abs(avgVout1-Vref1)<=settlingBand1);
    printCheck('Load 1 settling <= 4s', ...
        ~isnan(settlingTime1) && settlingTime1<=settlingLimit);
end

printCheck('Load 2 5 V regulation',abs(avgVout2-Vref2)<=settlingBand2);
printCheck('Load 2 settling <= 4s', ...
    ~isnan(settlingTime2) && settlingTime2<=settlingLimit);

fprintf('==============================================\n');
fprintf('NOTE: Voltage checks cover logged terminals only.\n');
fprintf('Internal MOSFET/diode voltage stresses not checked.\n');
fprintf('MPPT performance requires PV MPP comparison.\n');
fprintf('==============================================\n\n');

%% 14. STEADY-STATE PLOTS

plotStart = max(t(1),tEnd-0.10);
plotEnd = max(plotStart,tEnd-0.08);
plotIdx = t>=plotStart & t<=plotEnd;

figure;
plot(t(plotIdx),ipv(plotIdx),'LineWidth',1.2);
grid on;
xlabel('Time (s)');
ylabel('PV Current (A)');
title(sprintf('PV Current - %.0f W/m^2, %s', ...
    irradiance,upper(mode)));

figure;
plot(t(plotIdx),vout1(plotIdx),'LineWidth',1.2);
hold on;
plot(t(plotIdx),vout2(plotIdx),'LineWidth',1.2);
hold off;
grid on;
xlabel('Time (s)');
ylabel('Output Voltage (V)');
legend('Load 1','Load 2','Location','best');
title('Steady-State Load Voltages');

%% 15. FULL SIMULATION OUTPUT VOLTAGES

figure;
plot(t,vout1,'LineWidth',1.2);
hold on;
plot(t,vout2,'LineWidth',1.2);
hold off;
grid on;
xlabel('Time (s)');
ylabel('Output Voltage (V)');
legend('Load 1','Load 2','Location','best');
title('Dual-Load Voltage Response');

%% LOCAL FUNCTIONS

function data = alignSignal(ts,t,method)
    if nargin < 3
        method = 'linear';
    end

    sampleTime = ts.Time(:);
    data = squeeze(ts.Data);
    data = data(:);

    if numel(sampleTime) == 1
        data = repmat(data(1),size(t));
        return;
    end

    if ~isequal(sampleTime,t)
        data = interp1(sampleTime,data,t,method,'extrap');
    end
end

function printCheck(label,passed)
    if passed
        result = 'PASS';
    else
        result = 'FAIL';
    end
    fprintf('%-27s %s\n',[label ':'],result);
end
