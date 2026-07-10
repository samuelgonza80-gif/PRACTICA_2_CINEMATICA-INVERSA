classdef RobotAngular_Practica2_App < matlab.apps.AppBase
% =========================================================================
%  PRÁCTICA 2 – Control de posición de robot angular
%  CINEMÁTICA INVERSA Y ESPACIO DE TRABAJO
%  Compatible con MATLAB R2020a+
%
%  Trama esperada del Maestro (CSV @ 50 ms, 115200 bps):
%    px,py,pz,ref1,ref2,ref3,ret1,ret2,ret3,estado,codo,singular
%      px..pz   : coordenadas objetivo del efector (cm, 1 decimal)
%      ref1..3  : referencias articulares, escala data 0-180 (1 decimal)
%      ret1..3  : retroalimentación articular, escala data 0-180 (entero)
%      estado   : 1=CORRIENDO 0=PARADO
%      codo     : 1=arriba 0=abajo
%      singular : 1=configuración singular actual
% =========================================================================

    properties (Access = public)
        UIFigure           matlab.ui.Figure
        PuertoDropDown     matlab.ui.control.DropDown
        BaudiosEditField   matlab.ui.control.NumericEditField
        RefrescarButton    matlab.ui.control.Button
        ConectarButton     matlab.ui.control.Button
        DesconectarButton  matlab.ui.control.Button
        SimularButton      matlab.ui.control.Button
        HomeButton         matlab.ui.control.Button
        EstadoLabel        matlab.ui.control.Label

        % Indicadores luminosos (5a, 5e)
        RunLamp   matlab.ui.control.Lamp   % Verde  — operación iniciada
        StopLamp  matlab.ui.control.Lamp   % Rojo   — operación finalizada
        MovLamp   matlab.ui.control.Lamp   % Ámbar  — articulación en movimiento
        ComLamp   matlab.ui.control.Lamp   % Blanco — comunicación activa
        SingLamp  matlab.ui.control.Lamp   % Azul   — configuración singular

        % Longitudes de eslabones
        L0EditField  matlab.ui.control.NumericEditField
        L1EditField  matlab.ui.control.NumericEditField
        L2EditField  matlab.ui.control.NumericEditField
        L3EditField  matlab.ui.control.NumericEditField

        % Coordenadas del efector ingresadas por teclado (5b) y codo (5f)
        PxField    matlab.ui.control.EditField
        PyField    matlab.ui.control.EditField
        PzField    matlab.ui.control.EditField
        CodoField  matlab.ui.control.EditField

        % Coordenadas articulares ref / ret / error, 1 decimal (5c)
        Q1RefField   matlab.ui.control.EditField
        Q2RefField   matlab.ui.control.EditField
        Q3RefField   matlab.ui.control.EditField
        Q1RealField  matlab.ui.control.EditField
        Q2RealField  matlab.ui.control.EditField
        Q3RealField  matlab.ui.control.EditField
        Q1ErrField   matlab.ui.control.EditField
        Q2ErrField   matlab.ui.control.EditField
        Q3ErrField   matlab.ui.control.EditField

        % Matriz jacobiana, determinante (5d) y alerta singular (5e)
        JTable        matlab.ui.control.Table
        DetJField     matlab.ui.control.EditField
        SingularLabel matlab.ui.control.Label

        % Gráfica 3D con espacio de trabajo (5g)
        UIAxes3D  matlab.ui.control.UIAxes

        % Gráficas de evolución Q1(t), Q2(t), Q3(t) (5c)
        UIAxesQ1  matlab.ui.control.UIAxes
        UIAxesQ2  matlab.ui.control.UIAxes
        UIAxesQ3  matlab.ui.control.UIAxes
    end

    properties (Access = private)
        sp
        tmr
        modoSimulacion  = false
        t0              double = 0
        tiempo          double = []
        histQ1          double = []
        histQ2          double = []
        histQ3          double = []
        histQ1Ref       double = []
        histQ2Ref       double = []
        histQ3Ref       double = []
        ultimoQ         double = [0 90 -90]

        UMBRAL_SING     double = 100   % |det(J)| mínimo (cm^3), igual al Maestro

        rxBuffer   char = ''     % Acumulador de bytes seriales (lectura no bloqueante)
        hRobot                    % Handle línea principal del robot 3D
        hEfector                  % Handle marcador del efector (retroalimentación)
        hObjetivo                 % Handle marcador del objetivo (px,py,pz teclado)
        hEtiq                     % Handles de etiquetas de puntos
        hWorkOut                  % Handle esfera exterior del espacio de trabajo
        hWorkIn                   % Handle esfera interior del espacio de trabajo
        hQ1                       % Handle curva Q1(t) retroalimentación
        hQ2                       % Handle curva Q2(t) retroalimentación
        hQ3                       % Handle curva Q3(t) retroalimentación
        hQ1Ref                    % Handle curva Q1(t) referencia
        hQ2Ref                    % Handle curva Q2(t) referencia
        hQ3Ref                    % Handle curva Q3(t) referencia
    end

    % =====================================================================
    methods (Access = private)

        % -----------------------------------------------------------------
        function createComponents(app)
            app.UIFigure = uifigure('Visible','off');
            app.UIFigure.Position = [40 40 1360 730];
            app.UIFigure.Name     = 'Práctica 2 – Control de posición por cinemática inversa';
            app.UIFigure.Color    = [0.94 0.94 0.94];

            lbl = uilabel(app.UIFigure);
            lbl.Text = 'CONTROL DE POSICIÓN DE ROBOT ANGULAR  |  CINEMÁTICA INVERSA Y ESPACIO DE TRABAJO';
            lbl.FontWeight = 'bold'; lbl.FontSize = 18;
            lbl.HorizontalAlignment = 'center';
            lbl.Position = [10 692 1340 30];

            % ── Comunicación ─────────────────────────────────────────────
            pCom = uipanel(app.UIFigure,'Title','Comunicación Arduino Maestro');
            pCom.Position = [10 540 320 125];

            uilabel(pCom,'Text','Puerto:','Position',[18 72 60 22]);
            app.PuertoDropDown = uidropdown(pCom,'Position',[88 72 210 25]);
            app.PuertoDropDown.Items = {'SIN PUERTO'};
            app.PuertoDropDown.Value = 'SIN PUERTO';

            uilabel(pCom,'Text','Baudios:','Position',[18 42 60 22]);
            app.BaudiosEditField = uieditfield(pCom,'numeric','Position',[88 42 210 25]);
            app.BaudiosEditField.Value = 115200;   % Debe coincidir con Serial.begin() del Maestro

            app.RefrescarButton   = uibutton(pCom,'push','Text','Refrescar',   'Position',[ 15 10  85 25],'ButtonPushedFcn',@(~,~)refrescarPuertos(app));
            app.ConectarButton    = uibutton(pCom,'push','Text','Conectar',    'Position',[115 10  85 25],'ButtonPushedFcn',@(~,~)conectarArduino(app));
            app.DesconectarButton = uibutton(pCom,'push','Text','Desconectar', 'Position',[215 10  90 25],'ButtonPushedFcn',@(~,~)desconectarArduino(app));

            % ── Indicadores de operación (5a, 5e) ────────────────────────
            pLed = uipanel(app.UIFigure,'Title','Indicadores de operación');
            pLed.Position = [340 540 330 125];

            app.RunLamp  = uilamp(pLed,'Position',[ 20 58 35 35]); app.RunLamp.Color  = [0.45 0.45 0.45];
            app.StopLamp = uilamp(pLed,'Position',[ 84 58 35 35]); app.StopLamp.Color = [1 0 0];
            app.MovLamp  = uilamp(pLed,'Position',[148 58 35 35]); app.MovLamp.Color  = [0.45 0.45 0.45];
            app.ComLamp  = uilamp(pLed,'Position',[212 58 35 35]); app.ComLamp.Color  = [0.8 0.8 0.8];
            app.SingLamp = uilamp(pLed,'Position',[276 58 35 35]); app.SingLamp.Color = [0.45 0.45 0.45];

            uilabel(pLed,'Text','RUN',  'FontWeight','bold','HorizontalAlignment','center','Position',[  8 25 58 22]);
            uilabel(pLed,'Text','STOP', 'FontWeight','bold','HorizontalAlignment','center','Position',[ 72 25 58 22]);
            uilabel(pLed,'Text','MOV',  'FontWeight','bold','HorizontalAlignment','center','Position',[136 25 58 22]);
            uilabel(pLed,'Text','COM',  'FontWeight','bold','HorizontalAlignment','center','Position',[200 25 58 22]);
            uilabel(pLed,'Text','SING', 'FontWeight','bold','HorizontalAlignment','center','Position',[264 25 58 22]);

            % ── Posición del efector ingresada por teclado (5b, 5f) ──────
            pPos = uipanel(app.UIFigure,'Title','Posición del efector final (teclado matricial)');
            pPos.Position = [680 565 360 100];

            % Longitudes en una fila compacta
            uilabel(pPos,'Text','Longs.(cm):','FontWeight','bold','Position',[5 52 78 22]);
            uilabel(pPos,'Text','L0','Position',[ 87 52 18 22]);
            app.L0EditField = uieditfield(pPos,'numeric','Position',[105 52 42 22],'Value',7.5,'Limits',[0 Inf]);
            uilabel(pPos,'Text','L1','Position',[152 52 18 22]);
            app.L1EditField = uieditfield(pPos,'numeric','Position',[170 52 42 22],'Value',16.5,'Limits',[0 Inf]);
            uilabel(pPos,'Text','L2','Position',[217 52 18 22]);
            app.L2EditField = uieditfield(pPos,'numeric','Position',[235 52 42 22],'Value',22,'Limits',[0 Inf]);
            uilabel(pPos,'Text','L3','Position',[282 52 18 22]);
            app.L3EditField = uieditfield(pPos,'numeric','Position',[300 52 42 22],'Value',23,'Limits',[0 Inf]);

            % Coordenadas en cm ENTEROS (5b) y configuración de codo (5f)
            uilabel(pPos,'Text','px (cm)','Position',[ 10 26 50 22]);
            app.PxField = uieditfield(pPos,'text','Editable','off','Position',[ 60 26 52 22]);
            uilabel(pPos,'Text','py (cm)','Position',[122 26 50 22]);
            app.PyField = uieditfield(pPos,'text','Editable','off','Position',[172 26 52 22]);
            uilabel(pPos,'Text','pz (cm)','Position',[234 26 50 22]);
            app.PzField = uieditfield(pPos,'text','Editable','off','Position',[284 26 52 22]);

            uilabel(pPos,'Text','Configuración de codo:','FontWeight','bold','Position',[10 2 145 22]);
            app.CodoField = uieditfield(pPos,'text','Editable','off','Position',[160 2 120 22]);
            app.CodoField.FontWeight = 'bold';

            % ── Coordenadas articulares ref/ret/error, 1 decimal (5c) ────
            pVal = uipanel(app.UIFigure,'Title','Coordenadas articulares (grados sexagesimales)');
            pVal.Position = [680 380 360 175];

            uilabel(pVal,'Text','Referencia', 'FontWeight','bold','HorizontalAlignment','center','Position',[ 72 125 88 20]);
            uilabel(pVal,'Text','Retroalim.', 'FontWeight','bold','HorizontalAlignment','center','Position',[166 125 88 20]);
            uilabel(pVal,'Text','Error',      'FontWeight','bold','HorizontalAlignment','center','Position',[260 125 88 20]);

            etiq = {'Q1 (°)','Q2 (°)','Q3 (°)'};
            yp   = [95 65 35];
            for k = 1:3
                uilabel(pVal,'Text',etiq{k},'Position',[10 yp(k) 58 20]);
            end

            app.Q1RefField  = uieditfield(pVal,'text','Editable','off','Position',[ 72 95 88 22]);
            app.Q2RefField  = uieditfield(pVal,'text','Editable','off','Position',[ 72 65 88 22]);
            app.Q3RefField  = uieditfield(pVal,'text','Editable','off','Position',[ 72 35 88 22]);

            app.Q1RealField = uieditfield(pVal,'text','Editable','off','Position',[166 95 88 22]);
            app.Q2RealField = uieditfield(pVal,'text','Editable','off','Position',[166 65 88 22]);
            app.Q3RealField = uieditfield(pVal,'text','Editable','off','Position',[166 35 88 22]);

            app.Q1ErrField  = uieditfield(pVal,'text','Editable','off','Position',[260 95 88 22]);
            app.Q2ErrField  = uieditfield(pVal,'text','Editable','off','Position',[260 65 88 22]);
            app.Q3ErrField  = uieditfield(pVal,'text','Editable','off','Position',[260 35 88 22]);

            % ── Matriz jacobiana y determinante (5d, 5e) ──────────────────
            pJac = uipanel(app.UIFigure,'Title','Matriz jacobiana y determinante');
            pJac.Position = [1050 380 300 285];
            app.JTable = uitable(pJac,'Position',[10 105 280 150]);
            app.JTable.ColumnName     = {'dq1','dq2','dq3'};
            app.JTable.RowName        = {'x','y','z'};
            app.JTable.ColumnEditable = false(1,3);

            uilabel(pJac,'Text','det(J):','FontWeight','bold','Position',[10 68 55 22]);
            app.DetJField = uieditfield(pJac,'text','Editable','off','Position',[65 68 160 22]);

            app.SingularLabel = uilabel(pJac,'Text','', ...
                'FontWeight','bold','FontColor',[0.85 0 0], ...
                'HorizontalAlignment','center','Position',[10 25 280 30]);

            % ── Representación 3D con espacio de trabajo (5g) ─────────────
            p3D = uipanel(app.UIFigure,'Title','Representación 3D del robot angular y espacio de trabajo');
            p3D.Position = [10 100 660 432];
            app.UIAxes3D = uiaxes(p3D,'Position',[20 20 620 385]);
            title(app.UIAxes3D,'Robot angular 3 GDL');
            xlabel(app.UIAxes3D,'X (cm)'); ylabel(app.UIAxes3D,'Y (cm)'); zlabel(app.UIAxes3D,'Z (cm)');
            grid(app.UIAxes3D,'on'); view(app.UIAxes3D,135,25);

            % ── Gráficas de evolución articular (5c) ──────────────────────
            pGraf = uipanel(app.UIFigure,'Title','Evolución de coordenadas articulares  (referencia vs retroalimentación)');
            pGraf.Position = [680 100 670 270];
            app.UIAxesQ1 = uiaxes(pGraf,'Position',[ 18 30 200 205]);
            app.UIAxesQ2 = uiaxes(pGraf,'Position',[235 30 200 205]);
            app.UIAxesQ3 = uiaxes(pGraf,'Position',[452 30 200 205]);

            % ── Panel inferior ────────────────────────────────────────────
            pInf = uipanel(app.UIFigure,'Title','Prueba y estado');
            pInf.Position = [10 10 1340 82];

            app.SimularButton = uibutton(pInf,'push','Text','Iniciar simulación visual', ...
                'Position',[20 25 160 30],'ButtonPushedFcn',@(~,~)alternarSimulacion(app));
            app.HomeButton = uibutton(pInf,'push','Text','HOME visual', ...
                'Position',[195 25 110 30],'ButtonPushedFcn',@(~,~)homeVisual(app));
            app.EstadoLabel = uilabel(pInf, ...
                'Text','Esperando conexión con Arduino Maestro. Configure el puerto y pulse Conectar.', ...
                'FontWeight','bold','Position',[320 25 1000 30]);

            app.UIFigure.CloseRequestFcn = @(~,~)cerrarApp(app);
            app.UIFigure.Visible = 'on';
        end

        % -----------------------------------------------------------------
        function startup(app)
            refrescarPuertos(app);
            resetHistorial(app);
            limpiarIndicadores(app);
            prepararGraficasVacias(app);
            drawnow;
        end

        % -----------------------------------------------------------------
        function refrescarPuertos(app)
            try
                puertos = cellstr(serialportlist("available"));
            catch
                try
                    info = instrhwinfo('serial');
                    puertos = info.AvailableSerialPorts;
                catch
                    puertos = {};
                end
            end
            if isempty(puertos)
                puertos = {'SIN PUERTO'};
                app.EstadoLabel.Text = 'No se detectaron puertos COM disponibles.';
            end
            app.PuertoDropDown.Items = puertos;
            app.PuertoDropDown.Value = puertos{1};
        end

        % -----------------------------------------------------------------
        function conectarArduino(app)
            puerto = app.PuertoDropDown.Value;
            if strcmpi(puerto,'SIN PUERTO')
                app.EstadoLabel.Text = 'Seleccione un puerto COM válido antes de conectar.';
                return;
            end
            try
                detenerTimer(app);
                if ~isempty(app.sp)
                    clear app.sp;
                    app.sp = [];
                end
                app.sp = serialport(puerto, app.BaudiosEditField.Value);

                % Serial.println() envía \r\n → "CR/LF" consume ambos
                configureTerminator(app.sp, "CR/LF");

                % Timeout corto: evita que readline() bloquee el timer
                app.sp.Timeout = 1;

                % Esperar reset del Arduino por apertura del puerto (DTR)
                app.EstadoLabel.Text = 'Conectando — esperando reset del Arduino (2 s)...';
                drawnow;
                pause(2);

                flush(app.sp);
                app.rxBuffer = '';
                app.modoSimulacion = false;
                resetHistorial(app);
                app.ComLamp.Color = [1 1 1];
                app.EstadoLabel.Text = ['Conectado en ', puerto, ...
                    ' a ', num2str(app.BaudiosEditField.Value), ' bps. ', ...
                    'Presione RUN (tecla 1) en el teclado matricial.'];
                iniciarTimer(app);
            catch ME
                app.EstadoLabel.Text = ['Error al conectar: ', ME.message];
            end
        end

        % -----------------------------------------------------------------
        function desconectarArduino(app)
            detenerTimer(app);
            try
                if ~isempty(app.sp), clear app.sp; end
            catch
            end
            app.sp = [];
            app.modoSimulacion = false;
            app.ComLamp.Color = [0.8 0.8 0.8];
            limpiarIndicadores(app);
            app.EstadoLabel.Text = 'Arduino desconectado.';
        end

        % -----------------------------------------------------------------
        function iniciarTimer(app)
            app.t0  = tic;
            app.tmr = timer('ExecutionMode','fixedRate','Period', 0.05, ...
                            'BusyMode','drop', ...
                            'TimerFcn', @(~,~)actualizarTiempoReal(app));
            start(app.tmr);
        end

        % -----------------------------------------------------------------
        function detenerTimer(app)
            try
                if ~isempty(app.tmr) && isvalid(app.tmr)
                    stop(app.tmr); delete(app.tmr);
                end
            catch
            end
            app.tmr = [];
        end

        % -----------------------------------------------------------------
        function alternarSimulacion(app)
            app.modoSimulacion = ~app.modoSimulacion;
            if app.modoSimulacion
                app.SimularButton.Text = 'Detener simulación visual';
                resetHistorial(app);
                app.EstadoLabel.Text = 'Modo simulación visual activo — sin Arduino.';
                iniciarTimer(app);
            else
                detenerTimer(app);
                app.SimularButton.Text = 'Iniciar simulación visual';
                app.EstadoLabel.Text   = 'Simulación detenida.';
            end
        end

        % -----------------------------------------------------------------
        %  Callback del timer — 50 ms (20 actualizaciones/segundo)
        % -----------------------------------------------------------------
        function actualizarTiempoReal(app)
            if ~isvalid(app.UIFigure), return; end

            if app.modoSimulacion
                t     = toc(app.t0);
                qreal = [45*sin(0.4*t), 45+30*sin(0.3*t+0.5), -60+25*cos(0.35*t)];
                qref  = qreal + [2*sin(t), cos(0.7*t), -sin(0.9*t)];
                Pref  = cinematica(app, qref);
                [~, dJ] = jacobiana(app, qreal);
                codo     = double(qref(3) < 0);
                singular = double(abs(dJ) < app.UMBRAL_SING);
                actualizarConDatos(app, Pref, qref, qreal, 1, codo, singular);
            else
                if isempty(app.sp), return; end
                try
                    % ── HEARTBEAT → Arduino ───────────────────────────────
                    % Reinicia t_ultimo_rx en el Maestro antes del timeout
                    % de 2 000 ms → mantiene el LED BLANCO encendido.
                    write(app.sp, uint8(1), "uint8");

                    % ── Lectura NO bloqueante: tomar todos los bytes ──────
                    n = app.sp.NumBytesAvailable;
                    if n > 0
                        app.rxBuffer = [app.rxBuffer, char(read(app.sp, n, "uint8"))];
                    end

                    % Protección: si el buffer crece sin terminador, purgar
                    if numel(app.rxBuffer) > 800
                        app.rxBuffer = '';
                        return;
                    end

                    % ── Extraer la ÚLTIMA línea completa ──────────────────
                    idx = find(app.rxBuffer == newline);
                    if isempty(idx), return; end
                    completo     = app.rxBuffer(1:idx(end));
                    app.rxBuffer = app.rxBuffer(idx(end)+1:end);  % resto parcial

                    lineas = regexp(completo, '[\r\n]+', 'split');
                    lineas = lineas(~cellfun('isempty', strtrim(lineas)));
                    if isempty(lineas), return; end
                    linea = strtrim(lineas{end});   % solo la trama más reciente

                    % ── Parsear trama CSV de 12 campos ────────────────────
                    % px,py,pz,ref1,ref2,ref3,ret1,ret2,ret3,estado,codo,singular
                    datos = sscanf(linea, '%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f');
                    if numel(datos) ~= 12, return; end

                    pxyz     = datos(1:3).';
                    qref     = byteAGrados(app, datos(4:6));
                    qreal    = byteAGrados(app, datos(7:9));
                    estado   = datos(10);
                    codo     = datos(11);
                    singular = datos(12);
                    actualizarConDatos(app, pxyz, qref(:).', qreal(:).', estado, codo, singular);

                catch ME
                    app.EstadoLabel.Text = ['Fallo serial: ', ME.message];
                end
            end
        end

        % -----------------------------------------------------------------
        %  Conversión data 0-180 → grados (data = grados + 90)
        % -----------------------------------------------------------------
        function g = byteAGrados(~, b)
            g = double(b) - 90;          % data 0-180 → -90° a +90°
            g = max(-90, min(90, g));
        end

        % -----------------------------------------------------------------
        %  Cinemática directa — robot angular 3 GDL, 4 eslabones
        %
        %  L0: columna base fija (origen → eje Q1), siempre vertical
        %  L1: eslabón 1 (eje Q1 → eje Q2), vertical en posición cero
        %  L2: eslabón 2 (eje Q2 → eje Q3)
        %  L3: eslabón 3 (eje Q3 → efector final)
        %
        %  Puntos devueltos: [p0; p1; p2; p3; p4]  (5 × 3)
        % -----------------------------------------------------------------
        function [P, Puntos] = cinematica(app, q)
            L0 = app.L0EditField.Value;
            L1 = app.L1EditField.Value;
            L2 = app.L2EditField.Value;
            L3 = app.L3EditField.Value;
            q1 = deg2rad(q(1));
            q2 = deg2rad(q(2));
            q3 = deg2rad(q(3));

            p0 = [0, 0, 0];         % Origen base (suelo)
            p1 = [0, 0, L0];        % Tope columna base — eje de Q1
            p2 = [0, 0, L0+L1];     % Articulación 1 → eje de Q2
            p3 = [ L2*cos(q2)*cos(q1), ...
                   L2*cos(q2)*sin(q1), ...
                   L0+L1+L2*sin(q2)];  % Articulación 2 → eje de Q3

            p4 = [(L2*cos(q2)+L3*cos(q2+q3))*cos(q1), ...
                  (L2*cos(q2)+L3*cos(q2+q3))*sin(q1), ...
                   L0+L1+L2*sin(q2)+L3*sin(q2+q3)];   % Efector final

            P = p4;
            Puntos = [p0; p1; p2; p3; p4];
        end

        % -----------------------------------------------------------------
        %  Matriz jacobiana de posición (3×3) y su determinante
        %
        %    x = (L2·c2 + L3·c23)·c1
        %    y = (L2·c2 + L3·c23)·s1
        %    z = L0 + L1 + L2·s2 + L3·s23
        %
        %  det(J) = L2·L3·sin(q3)·(L2·cos(q2) + L3·cos(q2+q3))
        %  Singularidad de codo:   q3 = 0 o ±180° (brazo estirado)
        %  Singularidad de hombro: efector sobre el eje Z (alcance r = 0)
        % -----------------------------------------------------------------
        function [J, dJ] = jacobiana(app, q)
            L2 = app.L2EditField.Value;
            L3 = app.L3EditField.Value;
            q1 = deg2rad(q(1));
            q2 = deg2rad(q(2));
            q3 = deg2rad(q(3));

            s1 = sin(q1); c1 = cos(q1);
            s2 = sin(q2); c2 = cos(q2);
            s23 = sin(q2+q3); c23 = cos(q2+q3);

            r = L2*c2 + L3*c23;      % alcance horizontal
            v = L2*s2 + L3*s23;      % altura relativa al hombro

            J = [ -r*s1,  -v*c1,  -L3*s23*c1 ;
                   r*c1,  -v*s1,  -L3*s23*s1 ;
                   0,      r,      L3*c23    ];
            dJ = det(J);
        end

        % -----------------------------------------------------------------
        function actualizarConDatos(app, pxyz, qref, qreal, estado, codo, singular)
            qprev       = app.ultimoQ;
            app.ultimoQ = qreal;

            [~, Puntos] = cinematica(app, qreal);

            % Coordenadas ingresadas por teclado — cm ENTEROS (5b)
            app.PxField.Value = sprintf('%d', round(pxyz(1)));
            app.PyField.Value = sprintf('%d', round(pxyz(2)));
            app.PzField.Value = sprintf('%d', round(pxyz(3)));

            % Configuración de codo (5f)
            if codo == 1
                app.CodoField.Value = 'CODO ARRIBA';
                app.CodoField.BackgroundColor = [0.80 0.90 1.00];
            else
                app.CodoField.Value = 'CODO ABAJO';
                app.CodoField.BackgroundColor = [1.00 0.95 0.75];
            end

            % Coordenadas articulares — 1 decimal (5c)
            refF = [app.Q1RefField  app.Q2RefField  app.Q3RefField];
            retF = [app.Q1RealField app.Q2RealField app.Q3RealField];
            errF = [app.Q1ErrField  app.Q2ErrField  app.Q3ErrField];
            for k = 1:3
                refF(k).Value = sprintf('%.1f', qref(k));
                retF(k).Value = sprintf('%.1f', qreal(k));
                errF(k).Value = sprintf('%.1f', qref(k) - qreal(k));
            end

            % Jacobiana y determinante — a partir de la retroalimentación
            % de los sensores, con 3 decimales (5d)
            [J, dJ] = jacobiana(app, qreal);
            app.JTable.Data   = round(J, 3);
            app.DetJField.Value = sprintf('%.3f', dJ);

            % Alerta de configuración singular (5e)
            if singular == 1 || abs(dJ) < app.UMBRAL_SING
                app.SingLamp.Color        = [0.15 0.45 1];
                app.SingularLabel.Text    = '¡CONFIGURACIÓN SINGULAR!';
                app.DetJField.FontColor   = [0.85 0 0];
            else
                app.SingLamp.Color        = [0.45 0.45 0.45];
                app.SingularLabel.Text    = '';
                app.DetJField.FontColor   = [0 0 0];
            end

            % Lámparas de operación
            if estado == 1
                app.RunLamp.Color  = [0  0.85 0];
                app.StopLamp.Color = [0.7 0.7 0.7];
            else
                app.RunLamp.Color  = [0.7 0.7 0.7];
                app.StopLamp.Color = [1   0   0];
            end
            if norm(qreal - qprev) > 0.15
                app.MovLamp.Color = [1 0.65 0];
            else
                app.MovLamp.Color = [0.45 0.45 0.45];
            end
            if app.modoSimulacion
                app.ComLamp.Color = [0.7 0.7 0.7];
            else
                app.ComLamp.Color = [1 1 1];
            end

            plotRobot(app, Puntos, pxyz);
            agregarHistorial(app, qreal, qref);
        end

        % -----------------------------------------------------------------
        %  Gráfica 3D — robot + objetivo + límites del espacio de trabajo
        % -----------------------------------------------------------------
        function plotRobot(app, Puntos, pxyz)
            etiq = {'  Base','  Col. base','  Art. 1','  Art. 2','  Efector'};

            L0 = app.L0EditField.Value;  L1 = app.L1EditField.Value;
            L2 = app.L2EditField.Value;  L3 = app.L3EditField.Value;
            H    = L0 + L1;
            Rmax = L2 + L3;
            Rmin = abs(L2 - L3);

            if isempty(app.hRobot) || ~isvalid(app.hRobot)
                % ── Crear objetos gráficos UNA sola vez ──────────────────
                cla(app.UIAxes3D);
                hold(app.UIAxes3D,'on');

                % Espacio de trabajo: casquetes esféricos centrados en el
                % hombro (0,0,H). Exterior = alcance máximo L2+L3;
                % interior = hueco inalcanzable |L2−L3|.
                [sx, sy, sz] = sphere(28);
                app.hWorkOut = surf(app.UIAxes3D, Rmax*sx, Rmax*sy, H + Rmax*sz, ...
                    'FaceColor',[0 0.45 0.74],'FaceAlpha',0.05, ...
                    'EdgeColor',[0.35 0.55 0.80],'EdgeAlpha',0.15);
                app.hWorkIn  = surf(app.UIAxes3D, Rmin*sx, Rmin*sy, H + Rmin*sz, ...
                    'FaceColor',[0.85 0.33 0.10],'FaceAlpha',0.06, ...
                    'EdgeColor',[0.85 0.45 0.25],'EdgeAlpha',0.12);

                app.hRobot = plot3(app.UIAxes3D, Puntos(:,1), Puntos(:,2), Puntos(:,3), ...
                      '-o','LineWidth',4,'MarkerSize',8, ...
                      'Color',[0 0.45 0.74],'MarkerFaceColor',[0 0.45 0.74]);
                app.hEfector = plot3(app.UIAxes3D, Puntos(end,1), Puntos(end,2), Puntos(end,3), ...
                      's','MarkerSize',12,'LineWidth',2,'Color',[0.85 0.33 0.10], ...
                      'MarkerFaceColor',[0.85 0.33 0.10]);

                % Objetivo (px,py,pz) ingresado por teclado
                app.hObjetivo = plot3(app.UIAxes3D, pxyz(1), pxyz(2), pxyz(3), ...
                      'p','MarkerSize',16,'LineWidth',1.5,'Color',[0.47 0.67 0.19], ...
                      'MarkerFaceColor',[0.47 0.67 0.19]);

                app.hEtiq = gobjects(1,5);
                for k = 1:5
                    app.hEtiq(k) = text(app.UIAxes3D, Puntos(k,1), Puntos(k,2), Puntos(k,3), ...
                         etiq{k},'FontSize',9,'FontWeight','bold');
                end
                hold(app.UIAxes3D,'off');
                xlabel(app.UIAxes3D,'X (cm)'); ylabel(app.UIAxes3D,'Y (cm)'); zlabel(app.UIAxes3D,'Z (cm)');
                title(app.UIAxes3D,'Robot angular 3 GDL — espacio de trabajo');
                grid(app.UIAxes3D,'on'); view(app.UIAxes3D,135,25);
                legend(app.UIAxes3D, [app.hRobot, app.hObjetivo, app.hWorkOut], ...
                    {'Robot (retroalim.)','Objetivo (teclado)','Espacio de trabajo'}, ...
                    'Location','northeast');
            else
                % ── Solo actualizar datos (rápido, sin redibujar) ────────
                set(app.hRobot,    'XData',Puntos(:,1),  'YData',Puntos(:,2),  'ZData',Puntos(:,3));
                set(app.hEfector,  'XData',Puntos(end,1),'YData',Puntos(end,2),'ZData',Puntos(end,3));
                set(app.hObjetivo, 'XData',pxyz(1),      'YData',pxyz(2),      'ZData',pxyz(3));
                for k = 1:5
                    app.hEtiq(k).Position = Puntos(k,:);
                end
            end

            Ltot = H + Rmax + 5;
            if Ltot < 10, Ltot = 35; end
            xlim(app.UIAxes3D,[-Ltot Ltot]);
            ylim(app.UIAxes3D,[-Ltot Ltot]);
            zlim(app.UIAxes3D,[0 Ltot]);
        end

        % -----------------------------------------------------------------
        %  Historial y gráficas de evolución articular
        %  (ventana: 300 muestras = 15 s)
        % -----------------------------------------------------------------
        function agregarHistorial(app, qreal, qref)
            if isempty(app.tiempo)
                t = 0;
            else
                t = app.tiempo(end) + 0.05;
            end
            app.tiempo(end+1)    = t;
            app.histQ1(end+1)    = qreal(1);
            app.histQ2(end+1)    = qreal(2);
            app.histQ3(end+1)    = qreal(3);
            app.histQ1Ref(end+1) = qref(1);
            app.histQ2Ref(end+1) = qref(2);
            app.histQ3Ref(end+1) = qref(3);

            if numel(app.tiempo) > 300
                idx = (numel(app.tiempo)-299):numel(app.tiempo);
                app.tiempo    = app.tiempo(idx);
                app.histQ1    = app.histQ1(idx);
                app.histQ2    = app.histQ2(idx);
                app.histQ3    = app.histQ3(idx);
                app.histQ1Ref = app.histQ1Ref(idx);
                app.histQ2Ref = app.histQ2Ref(idx);
                app.histQ3Ref = app.histQ3Ref(idx);
            end

            if isempty(app.hQ1) || ~isvalid(app.hQ1)
                % ── Crear curvas UNA sola vez ────────────────────────────
                hold(app.UIAxesQ1, 'on');
                app.hQ1Ref = plot(app.UIAxesQ1, app.tiempo, app.histQ1Ref, '--', 'LineWidth',1.5,'Color',[0.85 0.33 0.10]);
                app.hQ1    = plot(app.UIAxesQ1, app.tiempo, app.histQ1,    '-',  'LineWidth',1.5,'Color',[0 0.45 0.74]);
                hold(app.UIAxesQ1, 'off');
                grid(app.UIAxesQ1,'on');
                title(app.UIAxesQ1,'Q1(t)');
                xlabel(app.UIAxesQ1,'t (s)'); ylabel(app.UIAxesQ1,'Q1 (°)');
                ylim(app.UIAxesQ1,[-100 100]);
                legend(app.UIAxesQ1, 'Referencia','Retroalim.','Location','best');

                hold(app.UIAxesQ2, 'on');
                app.hQ2Ref = plot(app.UIAxesQ2, app.tiempo, app.histQ2Ref, '--', 'LineWidth',1.5,'Color',[0.85 0.33 0.10]);
                app.hQ2    = plot(app.UIAxesQ2, app.tiempo, app.histQ2,    '-',  'LineWidth',1.5,'Color',[0.47 0.67 0.19]);
                hold(app.UIAxesQ2, 'off');
                grid(app.UIAxesQ2,'on');
                title(app.UIAxesQ2,'Q2(t)');
                xlabel(app.UIAxesQ2,'t (s)'); ylabel(app.UIAxesQ2,'Q2 (°)');
                ylim(app.UIAxesQ2,[-100 100]);
                legend(app.UIAxesQ2, 'Referencia','Retroalim.','Location','best');

                hold(app.UIAxesQ3, 'on');
                app.hQ3Ref = plot(app.UIAxesQ3, app.tiempo, app.histQ3Ref, '--', 'LineWidth',1.5,'Color',[0.85 0.33 0.10]);
                app.hQ3    = plot(app.UIAxesQ3, app.tiempo, app.histQ3,    '-',  'LineWidth',1.5,'Color',[0.49 0.18 0.56]);
                hold(app.UIAxesQ3, 'off');
                grid(app.UIAxesQ3,'on');
                title(app.UIAxesQ3,'Q3(t)');
                xlabel(app.UIAxesQ3,'t (s)'); ylabel(app.UIAxesQ3,'Q3 (°)');
                ylim(app.UIAxesQ3,[-100 100]);
                legend(app.UIAxesQ3, 'Referencia','Retroalim.','Location','best');
            else
                % ── Solo actualizar datos (rápido, sin redibujar) ────────
                set(app.hQ1,    'XData',app.tiempo,'YData',app.histQ1);
                set(app.hQ2,    'XData',app.tiempo,'YData',app.histQ2);
                set(app.hQ3,    'XData',app.tiempo,'YData',app.histQ3);
                set(app.hQ1Ref, 'XData',app.tiempo,'YData',app.histQ1Ref);
                set(app.hQ2Ref, 'XData',app.tiempo,'YData',app.histQ2Ref);
                set(app.hQ3Ref, 'XData',app.tiempo,'YData',app.histQ3Ref);
            end

            % Refresco de pantalla limitado a ~20 fps (no satura el hilo gráfico)
            drawnow limitrate
        end

        % -----------------------------------------------------------------
        function actualizarModeloDesdeCampos(app)
            % Invalidar el 3D para regenerar los casquetes del espacio de
            % trabajo con las nuevas longitudes.
            app.hRobot = [];
            P = cinematica(app, app.ultimoQ);
            actualizarConDatos(app, P, app.ultimoQ, app.ultimoQ, 1, ...
                double(app.ultimoQ(3) < 0), 0);
        end

        function homeVisual(app)
            resetHistorial(app);
            app.ultimoQ = [0 60 -75];      % reposo operativo
            P = cinematica(app, app.ultimoQ);
            actualizarConDatos(app, P, [0 60 -75], [0 60 -75], 1, 1, 0);
            app.EstadoLabel.Text = 'HOME visual: Q1=0°, Q2=+60°, Q3=−75° (reposo operativo).';
        end

        function limpiarIndicadores(app)
            campos = [app.PxField app.PyField app.PzField app.CodoField ...
                      app.Q1RefField  app.Q2RefField  app.Q3RefField ...
                      app.Q1RealField app.Q2RealField app.Q3RealField ...
                      app.Q1ErrField  app.Q2ErrField  app.Q3ErrField ...
                      app.DetJField];
            for k = 1:numel(campos), campos(k).Value = '---'; end
            app.CodoField.BackgroundColor = [0.96 0.96 0.96];
            app.JTable.Data = nan(3,3);   % tipo numérico consistente (evita
                                          % fallos del formateador interno)
            app.SingularLabel.Text = '';
            cla(app.UIAxes3D);
            title(app.UIAxes3D,'Esperando datos de Arduino Maestro...');
            xlabel(app.UIAxes3D,'X (cm)'); ylabel(app.UIAxes3D,'Y (cm)'); zlabel(app.UIAxes3D,'Z (cm)');
            grid(app.UIAxes3D,'on'); view(app.UIAxes3D,135,25);
            xlim(app.UIAxes3D,[-50 50]); ylim(app.UIAxes3D,[-50 50]); zlim(app.UIAxes3D,[0 75]);
            app.RunLamp.Color  = [0.7 0.7 0.7];
            app.StopLamp.Color = [1 0 0];
            app.MovLamp.Color  = [0.45 0.45 0.45];
            app.ComLamp.Color  = [0.8 0.8 0.8];
            app.SingLamp.Color = [0.45 0.45 0.45];

            % Invalidar handles: el cla los destruyó, forzar recreación
            app.hRobot = []; app.hEfector = []; app.hObjetivo = [];
            app.hEtiq = []; app.hWorkOut = []; app.hWorkIn = [];
        end

        function prepararGraficasVacias(app)
            cla(app.UIAxesQ1); title(app.UIAxesQ1,'Q1(t)'); xlabel(app.UIAxesQ1,'t (s)'); ylabel(app.UIAxesQ1,'Q1 (°)'); grid(app.UIAxesQ1,'on');
            cla(app.UIAxesQ2); title(app.UIAxesQ2,'Q2(t)'); xlabel(app.UIAxesQ2,'t (s)'); ylabel(app.UIAxesQ2,'Q2 (°)'); grid(app.UIAxesQ2,'on');
            cla(app.UIAxesQ3); title(app.UIAxesQ3,'Q3(t)'); xlabel(app.UIAxesQ3,'t (s)'); ylabel(app.UIAxesQ3,'Q3 (°)'); grid(app.UIAxesQ3,'on');

            % Invalidar handles: el cla los destruyó, forzar recreación
            app.hQ1 = []; app.hQ2 = []; app.hQ3 = [];
            app.hQ1Ref = []; app.hQ2Ref = []; app.hQ3Ref = [];
        end

        function resetHistorial(app)
            app.tiempo    = [];
            app.histQ1    = []; app.histQ2    = []; app.histQ3    = [];
            app.histQ1Ref = []; app.histQ2Ref = []; app.histQ3Ref = [];
        end

        function cerrarApp(app)
            detenerTimer(app);
            try, if ~isempty(app.sp), clear app.sp; end, catch, end
            delete(app.UIFigure);
        end

    end % methods private

    % =====================================================================
    methods (Access = public)
        function app = RobotAngular_Practica2_App
            createComponents(app);
            registerApp(app, app.UIFigure);

            % Cambios de longitud regeneran modelo y espacio de trabajo
            app.L0EditField.ValueChangedFcn = @(~,~)actualizarModeloDesdeCampos(app);
            app.L1EditField.ValueChangedFcn = @(~,~)actualizarModeloDesdeCampos(app);
            app.L2EditField.ValueChangedFcn = @(~,~)actualizarModeloDesdeCampos(app);
            app.L3EditField.ValueChangedFcn = @(~,~)actualizarModeloDesdeCampos(app);

            startup(app);
            if nargout == 0, clear app; end
        end
        function delete(app)
            detenerTimer(app);
        end
    end

end % classdef
