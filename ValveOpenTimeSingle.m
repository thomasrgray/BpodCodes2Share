function ValveOpenTimeSingle
% ValveOpenTimeSingle
% Calibrate Bpod Valve Module v2 with ONE open-time per run.
%   open  = [79, valve]   % 'O'
%   close = [67, valve]   % 'C'
% Duration is controlled by the state TIMER
% Edit the USER SETTINGS block below to pick valves, open time (0.005–0.030 s), and repeats. 
% The script will:
%   1) Load 'O'/'C' messages into the chosen valve module target
%   2) For each requested valve, open for OpenTimeSec, then close
%   3) Repeat RepeatsPerValve times with ITI gaps
%
% Run: clear; ValveOpenTimeSingle

global BpodSystem

%% ---------- USER SETTINGS ----------
ValveModuleTarget = 'ValveModule1';  % select target module
ValveList         = [1];             % which valve(s) to test (1..8). You can put several, e.g. [1 3 5]
OpenTimeSec       = 0.015;           % ONE open time (seconds). Clamped to 0.005–0.030
RepeatsPerValve   = 5;               % how many cycles per valve
ITIsec            = 1.0;             % time between repeats
InterValveGap     = 2.0;             % time between different valves

% Set open time to your requested range
OpenTimeSec = max(0.005, min(0.030, OpenTimeSec));
assert(all(ValveList>=1 & ValveList<=8), 'Valve numbers must be in 1..8');

%% ---------- Bring up Bpod if needed ----------
if isempty(BpodSystem)
    Bpod;  % launches Bpod GUI/session if not already up
end

%% ---------- Load serial messages in the SAME format ('O'/'C') ----------
% Build table: row 1=open v1, row 2=close v1, row 3=open v2, row 4=close v2, ...
msgs = cell(1, numel(ValveList)*2);
for i = 1:numel(ValveList)
    v = uint8(ValveList(i));
    msgs{2*i-1} = uint8([79, v]);  % 'O', valve
    msgs{2*i}   = uint8([67, v]);  % 'C', valve
end

ok = LoadSerialMessages(ValveModuleTarget, msgs);
if ok ~= 1
    error('Failed to load serial messages on target "%s". Is the Valve Module enumerated?', num2str(ValveModuleTarget));
end

% For convenience: map valve -> (openIdx, closeIdx)
openIdx  = containers.Map('KeyType','double','ValueType','double');
closeIdx = containers.Map('KeyType','double','ValueType','double');
for i = 1:numel(ValveList)
    openIdx(ValveList(i))  = 2*i-1;
    closeIdx(ValveList(i)) = 2*i;
end

fprintf('ValveOpenTimeSingle_IRStyle using target "%s"\n', num2str(ValveModuleTarget));
fprintf('Open time = %.3f s, repeats = %d, valves = %s\n', OpenTimeSec, RepeatsPerValve, mat2str(ValveList));

%% ---------- Build state machine ----------
sma = NewStateMachine();

% Small start pad
sma = AddState(sma, 'Name','Start', ...
    'Timer', 0.1, ...
    'StateChangeConditions', {'Tup', 'V1_Rep1'}, ...
    'OutputActions', {});

% Chain states for each valve and each repeat:
for vi = 1:numel(ValveList)
    v = ValveList(vi);

    for rep = 1:RepeatsPerValve
        % Names
        nmOpen  = sprintf('V%d_Rep%d', v, rep);
        nmClose = sprintf('V%d_Close_%d', v, rep);
        nmITI   = sprintf('ITI_V%d_Rep%d', v, rep);

        % Open (send 'O',v). Keep it open for OpenTimeSec via TIMER.
        sma = AddState(sma, 'Name', nmOpen, ...
            'Timer', OpenTimeSec, ...
            'StateChangeConditions', {'Tup', nmClose}, ...
            'OutputActions', {ValveModuleTarget, openIdx(v)});

        % Close (send 'C',v)
        sma = AddState(sma, 'Name', nmClose, ...
            'Timer', 0, ...
            'StateChangeConditions', {'Tup', nmITI}, ...
            'OutputActions', {ValveModuleTarget, closeIdx(v)});

        % ITI (between repeats)
        if rep < RepeatsPerValve
            nextState = sprintf('V%d_Rep%d', v, rep+1);
        else
            % after last repeat for this valve, either go to next valve first repeat, or EndValveGap
            if vi < numel(ValveList)
                nextState = sprintf('ValveGap_%d', vi);
            else
                nextState = 'End';
            end
        end

        sma = AddState(sma, 'Name', nmITI, ...
            'Timer', ITIsec, ...
            'StateChangeConditions', {'Tup', nextState}, ...
            'OutputActions', {});
    end

    % Extra time between valves numbers (except after the last)
    if vi < numel(ValveList)
        nextFirst = sprintf('V%d_Rep1', ValveList(vi+1));
        sma = AddState(sma, 'Name', sprintf('ValveGap_%d', vi), ...
            'Timer', InterValveGap, ...
            'StateChangeConditions', {'Tup', nextFirst}, ...
            'OutputActions', {});
    end
end

% End
sma = AddState(sma, 'Name','End', ...
    'Timer', 0.1, ...
    'StateChangeConditions', {'Tup', 'exit'}, ...
    'OutputActions', {});

%% ---------- Go ----------
SendStateMachine(sma);
RawEvents = RunStateMachine; %#ok<NASGU>
fprintf('Done. Tested valves %s at %.1f ms x %d reps.\n', mat2str(ValveList), OpenTimeSec*1000, RepeatsPerValve);
end
