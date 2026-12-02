# Firmware del Arduino Mega 2560 (FutBot Omni)

El Arduino solo lee los sensores (encoders, IMU BNO085) y mueve los motores (Adafruit Motor Shield V2);
el control de alto nivel corre en Python en la Raspberry Pi 5 por USB serial (`/dev/ttyACM0`, 115200).

| Carpeta | Estado | Lo usa | Qué tiene |
|---|---|---|---|
| [`FutBot_fw_v5/`](FutBot_fw_v5/) | **Flasheado en el Mega** | `Mobile_Final/`, `tarea_velocidad_u3/`, `Proyecto_Robot_Control/` | PID de rueda con signo + feedforward, PWM hasta 255, `{PWM,p1,p2,p3}`, `{W,r1,r2,r3}`, `{GAIN,...}`, `{LIM,...}`, `{FF,0/1}`, `{TEL,1}` (telemetría `T,...` a 50 Hz), `{DBG,1}`, `{CFG}`, `s` (paro). Paro si no recibe comandos en 500 ms |
| [`FutBot_fw_v4/`](FutBot_fw_v4/) | Anterior | `tarea_odometria/` | Lazo abierto, telemetría para odometría |
| [`FutBot_fw_v3/`](FutBot_fw_v3/) | Anterior | | v2 + reset del BNO085 en D7 (drenador abierto) y recuperación automática de la IMU |
| [`FutBot_fw_v2/`](FutBot_fw_v2/) | Anterior | | Reintentos de la IMU, no se reinicia si falta el BNO085 |

Para cambiar de versión hay que flashear la que pida cada proyecto: las apps de Python revisan el nombre
del firmware al conectar y no envían nada si no coincide.

## Configuración del robot (`robot_config.h`)

- Ruedas omni a **270° (rueda 1, M2), 30° (rueda 2, M3), 150° (rueda 3, M4)**, L = 95 mm, ruedas de 38 mm.
- Encoders: 120 cuentas por vuelta; rueda 1 D3/D24, rueda 2 D2/D30, rueda 3 D18/D38.
- **Sentido de los motores (desde el 2-dic-2026, chasis nuevo):**
  `MOTOR1_REVERSED = true`, `MOTOR2_REVERSED = true`, `MOTOR3_REVERSED = false`.
  Con el chasis nuevo los motores 1 y 3 quedaron con la polaridad invertida (antes `false/true/true`).
  Las banderas solo cambian la salida al motor; los encoders y la telemetría no cambian.
  Verificado en el piso: cada rueda con PWM positivo da encoder positivo y giro CCW, y el robot avanza,
  retrocede y se mueve de lado en la dirección correcta. Si se vuelven a cablear los motores, revisar
  estas banderas.
- IMU BNO085 en 0x4A, montada boca abajo (el signo del giroscopio Z se corrige en Python), RST en D7.

## Compilar y flashear

Con `arduino-cli` (placa `arduino:avr:mega`):

```bash
arduino-cli compile --fqbn arduino:avr:mega --libraries libraries FutBot_fw_v5
arduino-cli upload  -p /dev/ttyACM0 --fqbn arduino:avr:mega FutBot_fw_v5
```

Detener antes cualquier app que tenga abierto el puerto serial (menú `robot` -> detener todo).

## Bibliotecas

La carpeta `libraries/` no se sube (son bibliotecas de terceros). Instalar con el gestor de bibliotecas
de Arduino o `arduino-cli lib install`:

- Adafruit Motor Shield V2 Library
- Adafruit BNO08x (y sus dependencias Adafruit BusIO y Adafruit Unified Sensor)
- VL53L0X (Pololu), para el sensor de distancia (opcional, hoy desconectado)
