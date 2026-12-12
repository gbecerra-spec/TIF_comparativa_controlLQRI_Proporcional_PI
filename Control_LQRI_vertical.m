function resultado = Control_LQRI_vertical()

    % Control LQRI vertical del BlueROV2 mediante ROS 2.
    % Profundidad positiva hacia abajo.
    %
    % Modelo nominal no identificado:
    % mEff y Dv son supuestos iniciales y deben sustituirse
    % cuando se disponga de parámetros del vehículo.

    %% 1. Tiempo de muestreo y modelo nominal
    Ts = 0.20;              % s
    tiempoTotal = 60;       % s

    mEff = 15;              % kg, supuesto nominal
    Dv   = 8;               % N*s/m, supuesto nominal

    % Estados de planta: [profundidad relativa; velocidad vertical]
    % Entrada u: magnitud de empuje por propulsor.
    % Se supone que ambos propulsores verticales contribuyen.
    Ac = [0       1;
          0  -Dv/mEff];

    Bc = [0;
          2/mEff];

    Cc = [1 0];
    Dc = 0;

    % Modelo discreto con retención de orden cero
    sysd = c2d(ss(Ac, Bc, Cc, Dc), Ts, 'zoh');
    Ad = sysd.A;
    Bd = sysd.B;

    % Estado aumentado: [d-r; velocidad; integral del error]
    Aaug = [Ad,       zeros(2,1);
           -Ts*Cc,    1];

    Baug = [Bd;
            0];

    % Pesos nominales del LQRI
    Q = diag([100, 10, 2]);
    R = 10;

    K = dlqr(Aaug, Baug, Q, R);

    if ~isequal(size(K), [1 3])
        error('K debe ser una matriz de 1x3. Revisa Aaug y Baug.');
    end

    polosCerrados = eig(Aaug - Baug*K);
    if any(abs(polosCerrados) >= 1)
        error('El modelo nominal produce polos cerrados no estables.');
    end

    fprintf('Ganancia LQRI K = [%.6g  %.6g  %.6g]\n', K);

    %% 2. Conexión ROS 2
    nodo = ros2node("/matlab_control_lqri_vertical", 0);

    subPose = ros2subscriber( ...
        nodo, "/bluerov2/pose_gt", "geometry_msgs/Pose");

    pub5 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster5", "std_msgs/Float64");

    pub6 = ros2publisher( ...
        nodo, "/bluerov2/cmd_thruster6", "std_msgs/Float64");

    % Al terminar o interrumpir, enviar empuje cero
    apagar = onCleanup(@() enviarCero(pub5, pub6));

    msg5 = ros2message(pub5);
    msg6 = ros2message(pub6);

    msg5.data = 0.0;
    msg6.data = 0.0;
    send(pub5, msg5);
    send(pub6, msg6);
    pause(1);

    %% 3. Pose inicial
    poseInicial = receive(subPose, 5);
    z0 = poseInicial.position.z;

    %% 4. Referencia, límites y reserva de datos
    referenciaDeseada = 1.0;    % m
    empujeMaximo = 15.0;         % N por propulsor
    bandaMuerta = 0.005;         % m

    profundidadMinima = -0.05;  % m relativos a z0
    profundidadMaxima = 1.10;   % m relativos a z0

    % Memoria preasignada: no se amplían arreglos dentro del ciclo
    N = round(tiempoTotal / Ts);

    tiempo = zeros(N,1);
    deltaT = zeros(N,1);
    referencia = referenciaDeseada * ones(N,1);
    profundidad = zeros(N,1);
    errorProfundidad = zeros(N,1);
    velocidad = zeros(N,1);
    integralError = zeros(N,1);
    empujeSinSaturar = zeros(N,1);
    empuje = zeros(N,1);
    empuje5 = zeros(N,1);
    empuje6 = zeros(N,1);
    saturado = false(N,1);

    %% 5. Inicialización del lazo
    acumuladoError = 0;
    velocidadAnterior = 0;
    profundidadAnterior = 0;
    tiempoAnterior = 0;
    reloj = tic;
    muestras = 0;

    %% 6. Lazo LQRI
    for k = 1:N
        pause(Ts);

        poseActual = subPose.LatestMessage;

        tiempo(k) = toc(reloj);
        deltaT(k) = tiempo(k) - tiempoAnterior;

        if deltaT(k) <= 0
            deltaT(k) = Ts;
        end
        tiempoAnterior = tiempo(k);

        profundidad(k) = z0 - poseActual.position.z;
        errorProfundidad(k) = referenciaDeseada - profundidad(k);

        % Derivada discreta de profundidad: velocidad positiva hacia abajo
        velocidad(k) = ...
            (profundidad(k) - profundidadAnterior) / deltaT(k);

        profundidadAnterior = profundidad(k);
        muestras = k;

        % Protección por límites de profundidad
        if profundidad(k) < profundidadMinima || ...
                profundidad(k) > profundidadMaxima

            msg5.data = 0.0;
            msg6.data = 0.0;
            send(pub5, msg5);
            send(pub6, msg6);

            warning('Se alcanzó el límite de profundidad configurado.');
            break;
        end

        % Estado LQRI: [d-r; velocidad; integral del error]
        estado = [profundidad(k) - referenciaDeseada;
                  velocidad(k);
                  acumuladoError];

        % Ley de control de realimentación de estados
        empujeSinSaturar(k) = -K * estado;

        % Saturación del comando por propulsor
        empuje(k) = min(max(empujeSinSaturar(k), -empujeMaximo), ...
            empujeMaximo);

        saturado(k) = abs(empuje(k) - empujeSinSaturar(k)) > 1e-9;

        % Actualiza la integral fuera de banda muerta.
        % Congela si la integración empuja más hacia la saturación.
        if abs(errorProfundidad(k)) > bandaMuerta
            integralTentativa = acumuladoError + ...
                errorProfundidad(k) * deltaT(k);

            estadoTentativo = [profundidad(k) - referenciaDeseada;
                               velocidad(k);
                               integralTentativa];

            empujeTentativo = -K * estadoTentativo;

            if abs(empujeTentativo) <= empujeMaximo || ...
                    sign(errorProfundidad(k)) ~= sign(empujeTentativo)
                acumuladoError = integralTentativa;
            end
        end

        integralError(k) = acumuladoError;

        % Mapeo de signos usado por tu código PI que ya funcionaba
        empuje5(k) = -empuje(k);
        empuje6(k) =  empuje(k);

        msg5.data = empuje5(k);
        msg6.data = empuje6(k);
        send(pub5, msg5);
        send(pub6, msg6);
    end

    %% 7. Recorte si el lazo se detuvo antes del tiempo previsto
    tiempo = tiempo(1:muestras);
    deltaT = deltaT(1:muestras);
    referencia = referencia(1:muestras);
    profundidad = profundidad(1:muestras);
    errorProfundidad = errorProfundidad(1:muestras);
    velocidad = velocidad(1:muestras);
    integralError = integralError(1:muestras);
    empujeSinSaturar = empujeSinSaturar(1:muestras);
    empuje = empuje(1:muestras);
    empuje5 = empuje5(1:muestras);
    empuje6 = empuje6(1:muestras);
    saturado = saturado(1:muestras);

    % Envía cero antes de mostrar resultados
    clear apagar

    %% 8. Tabla de resultados
    resultado = table( ...
        tiempo, deltaT, referencia, profundidad, errorProfundidad, ...
        velocidad, integralError, empujeSinSaturar, empuje, ...
        empuje5, empuje6, saturado, ...
        'VariableNames', { ...
        'Tiempo_s', 'DeltaT_s', 'Referencia_m', 'Profundidad_m', ...
        'Error_m', 'Velocidad_m_s', 'IntegralError_m_s', ...
        'ControlSinSaturar_N', 'ControlSaturado_N', ...
        'Thruster5_N', 'Thruster6_N', 'Saturado'});

    %% 9. Gráficas
    figure('Name','Control LQRI vertical BlueROV2');

    subplot(5,1,1);
    plot(tiempo, referencia, '--', 'LineWidth', 1.3);
    hold on;
    plot(tiempo, profundidad, 'LineWidth', 1.3);
    hold off;
    grid on;
    ylabel('Profundidad [m]');
    legend('Referencia','Medida','Location','best');
    title('Control LQRI vertical');

    subplot(5,1,2);
    plot(tiempo, errorProfundidad, 'LineWidth', 1.2);
    grid on;
    ylabel('Error [m]');

    subplot(5,1,3);
    plot(tiempo, velocidad, 'LineWidth', 1.2);
    grid on;
    ylabel('Velocidad [m/s]');

    subplot(5,1,4);
    plot(tiempo, integralError, 'LineWidth', 1.2);
    grid on;
    ylabel('Integral [m s]');

    subplot(5,1,5);
    plot(tiempo, empuje, 'LineWidth', 1.2);
    hold on;
    plot(tiempo, empuje5, '--');
    plot(tiempo, empuje6, ':');
    hold off;
    grid on;
    xlabel('Tiempo [s]');
    ylabel('Empuje [N]');
    legend('u saturado','Thruster 5','Thruster 6', ...
        'Location','best');

end


function enviarCero(pub5, pub6)
    try
        msg5 = ros2message(pub5);
        msg6 = ros2message(pub6);

        msg5.data = 0.0;
        msg6.data = 0.0;

        send(pub5, msg5);
        send(pub6, msg6);
    catch
        % No hay acción si ROS 2 ya se desconectó.
    end
end