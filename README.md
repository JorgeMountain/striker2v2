# striker2v2

Firmware para ESP32-S3 y servidor web/TCP de control remoto de un robot triciclo con motores BLDC, sensores magneticos AS5600 (I2C y salidas analogicas) e IMU BNO055. El dispositivo se conecta por Wi-Fi a un servidor Python que recibe ordenes desde una interfaz web y las reenvia por TCP a la tarjeta.

## Arquitectura general
- **Firmware (`main/`)**: proyecto ESP-IDF que inicializa Wi-Fi, sensores (AS5600 + BNO055) y tres motores BLDC controlados por MCPWM. Incluye cliente TCP que consume ordenes de movimiento y las traduce a patrones de duty cycle.
- **Servidor (`server/`)**: aplicacion Python con Flask + Flask-SocketIO. Publica un panel web para enviar comandos y mantiene un socket TCP con la ESP32-S3 para reenviar cada orden.
- **Frontend (`server/templates` y `server/static`)**: panel sencillo con botones de direccion, deslizador de velocidad y log en tiempo real de los mensajes emitidos por la tarjeta.

## Requisitos
### Firmware (ESP-IDF)
- Espressif ESP-IDF v5.x (probado con `esp32s3`).
- Python 3.x y dependencias de ESP-IDF.
- Cable USB para flashear y monitorizar la placa.

### Servidor y panel web
- Python >= 3.10.
- Dependencias: `flask`, `flask-socketio` (instala tambien `eventlet` o `gevent` para WebSocket eficiente).
  ```bash
  python -m venv .venv
  .venv\Scripts\activate            # PowerShell / CMD
  pip install flask flask-socketio eventlet
  ```

## Configuracion del firmware
1. Clona el repositorio y exporta el entorno de ESP-IDF (`. $IDF_PATH/export.sh` en sistemas Unix o `export.ps1` en PowerShell).
2. Configura la tarjeta objetivo (si no esta en el `sdkconfig`):
   ```bash
   idf.py set-target esp32s3
   ```
3. Personaliza los parametros Wi-Fi y del servidor desde `idf.py menuconfig` -> `Car Control Configuration`:
   - `Wi-Fi SSID` / `Wi-Fi Password`.
   - `Python server IPv4` y `TCP port` (deben corresponder al PC que ejecuta `server/main.py`).
   - `Motor default percent` (potencia base en % cuando no se especifica en el comando).
4. Revisa la asignacion de pines en `main/init.h` y `main/main.c`:
   - Pines I2C (`AS5600_I2C_*`), canales ADC para salidas analogicas.
   - Pines MCPWM (`M1_PWM_GPIO`, etc.) para los controladores BLDC.
   Ajusta los valores si tu hardware difiere.

### Compilacion y carga
```bash
idf.py menuconfig        # opcional tras la primera vez
idf.py build
idf.py flash -p COMx     # reemplaza COMx por el puerto serie
idf.py monitor
```
Durante el arranque se inicializan sensores, motores y el cliente TCP. La tarjeta intenta conectarse al servidor configurado y, en caso de fallo, reintenta cada 2 segundos.

## Servidor de control
1. Activa el entorno virtual e instala dependencias (ver arriba).
2. Ejecuta el servidor indicando los puertos deseados (por defecto 9000 para TCP y 5000 para la web):
   ```bash
   python server/main.py --host 0.0.0.0 --port 9000 --webport 5000
   ```
3. Abre un navegador en `http://localhost:5000` (o la IP del PC) para acceder al panel.  
   - El panel envia comandos por WebSocket -> Flask-SocketIO -> socket TCP hacia la ESP32-S3.
   - El log muestra tanto las ordenes enviadas como las respuestas provenientes de la tarjeta.

## Protocolo de comandos (TCP)
Las ordenes son lineas ASCII terminadas en `\n`. Los comandos incluyen alias en ingles y espanol.

| Comando                | Parametros             | Descripcion |
|------------------------|------------------------|-------------|
| `STOP` / `ALTO`        | -                      | Detiene los tres motores. |
| `SPEED <0-100>`        | porcentaje             | Ajusta la potencia base utilizada al omitir argumentos en otros comandos. |
| `FORWARD [pct]`        | opcional porcentaje    | Avance; motores con patron `[+1, 0, -1]`. |
| `BACKWARD [pct]`       | opcional porcentaje    | Retroceso; patron `[-1, 0, +1]`. |
| `LEFT [pct]`           | opcional porcentaje    | Giro izquierda; patron `[-1, +1, -1]`. |
| `RIGHT [pct]`          | opcional porcentaje    | Giro derecha; patron `[+1, -1, +1]`. |
| `SPIN [pct]`           | opcional porcentaje    | Giro sobre eje; mismos valores en los tres motores. |
| `CUSTOM a b c`         | tres porcentajes       | Asigna duty individual a cada motor (valores entre -100 y 100). |
| `PING`                 | -                      | Mantiene viva la conexion, se registra en log. |

Si no se especifica porcentaje, el firmware utiliza `Motor default percent`. Los valores negativos invierten el sentido del motor; internamente se ajustan pulsos PWM y senal de reversa (`bldc_pwm.c`).

## Sensores y telemetria
- **AS5600**: se inicializa via I2C; tambien se leen dos salidas analogicas mediante ADC1. El firmware imprime estado (status, AGC, magnitud, angulo) y, si los analogicos estan disponibles, muestra angulos interpolados.
- **BNO055**: se usa para obtener yaw/pitch/roll. Asegurate de conectar el pin de reset segun lo definido en `main.c` (`GPIO_NUM_14` / `GPIO_NUM_13`).
- Los datos se envian al monitor serie (`idf.py monitor`) cada 500 ms.

## Estructura del repositorio
- `CMakeLists.txt`: punto de entrada de CMake/ESP-IDF.
- `main/`: codigo de firmware.
  - `main.c`: logica principal, Wi-Fi, comandos, bucle de sensores.
  - `init.c` / `init.h`: utilidades de inicializacion de AS5600 y ADC.
  - `bldc_pwm.c` / `.h`: controlador MCPWM para ESCs de los BLDC.
  - `as5600_lib.*`, `bno055.*`: librerias especificas de los sensores.
  - `Kconfig.projbuild`: menu de configuracion propio.
- `server/`: servidor Python + interfaz web.
  - `main.py`: servidor TCP + WebSocket.
  - `templates/index.html`, `static/style.css`: frontend.
- `sdkconfig`: configuracion actual del proyecto (generado).

## Consejos y resolucion de problemas
- Verifica que el servidor este accesible desde la red Wi-Fi de la tarjeta (IP y puerto abiertos).
- En Windows, habilita UTF-8 (`chcp 65001`) si observas caracteres extranos en logs o en el panel web.
- Ajusta `MOTOR_PWM_*` en `main.c` segun los requerimientos de tu ESC (frecuencia y rango de duty en microsegundos).
- Usa `idf.py monitor` para revisar mensajes de conexion Wi-Fi y los datos de sensores; presiona `Ctrl+]` para salir.

## Licencia
No se ha definido licencia explicita. Anade una licencia (por ejemplo MIT, Apache-2.0) antes de distribuir el firmware.
