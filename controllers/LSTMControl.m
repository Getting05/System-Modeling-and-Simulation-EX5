function Fx = LSTMControl(states)
%LSTMCONTROL Sequence neural-network controller with LQR safe fallback.
%
% Interface retained from experiment 3:
%   Fx = LSTMControl(states)
%   states = [x; dx; theta1; dtheta1; theta2; dtheta2]
%
% The trained recurrent policy is saved by trainLSTMController.m. Its LSTM
% state is retained between calls and explicitly reset at the beginning of
% each episode by resetControllerState('LSTM').

global LSTM_MODEL_FILE LSTM_FORCE_LIMIT LSTM_RESET_REQUEST
persistent net normData loadedFile warnedFallback

X = states(:);
if numel(X) ~= 6
    error('LSTMControl: states must be a 6-by-1 vector.');
end

if isempty(LSTM_FORCE_LIMIT)
    LSTM_FORCE_LIMIT = 120;
end
if isempty(LSTM_MODEL_FILE)
    cfg = experiment4Config();
    LSTM_MODEL_FILE = cfg.lstm.modelFile;
end

if exist(LSTM_MODEL_FILE, 'file') ~= 2
    if isempty(warnedFallback) || ~warnedFallback
        warning('LSTM model not trained; LSTMControl temporarily uses LQRControl. Run trainLSTMController first.');
        warnedFallback = true;
    end
    Fx = LQRControl(X);
    Fx = min(max(Fx, -LSTM_FORCE_LIMIT), LSTM_FORCE_LIMIT);
    return;
end

if isempty(net) || isempty(loadedFile) || ~strcmp(loadedFile, LSTM_MODEL_FILE)
    modelData = load(LSTM_MODEL_FILE, 'net', 'muX', 'sigmaX', 'muU', 'sigmaU');
    net = resetState(modelData.net);
    normData = modelData;
    loadedFile = LSTM_MODEL_FILE;
end

if ~isempty(LSTM_RESET_REQUEST) && LSTM_RESET_REQUEST
    net = resetState(net);
    LSTM_RESET_REQUEST = false;
end

inputNorm = (X - normData.muX)./normData.sigmaX;
[net, actionNorm] = predictAndUpdateState(net, inputNorm, 'ExecutionEnvironment', 'cpu');
Fx = double(actionNorm(1)*normData.sigmaU + normData.muU);
Fx = min(max(Fx, -LSTM_FORCE_LIMIT), LSTM_FORCE_LIMIT);
end
