# AMR Final U3: control de orientación y seguimiento de trayectorias

**Advanced Mobile Robotics, Final Test Unit 3** (Universidad Politécnica de Yucatán).
Control de **orientación (rumbo)** con un controlador **P** y un **PID** (reto extra) sobre los
controladores de velocidad de rueda de la Assignment 1, para seguir trayectorias **recta, círculo y
cuadrado** corrigiendo la orientación con la retroalimentación de los sensores (giroscopio + encoders).
El robot (FutBot Omni, 3 ruedas omnidireccionales) se maneja como **diferencial** y tiene además un
**modo omni** y una función de **recuperación** si lo detienen o lo empujan.

**Informe:** [`reporte/AMR_FT_U3_Fernando_Euan.pdf`](reporte/AMR_FT_U3_Fernando_Euan.pdf)
(se regenera con `../tarea_odometria/venv/bin/python reporte/build_report.py` desde esta carpeta;
todas las cifras salen de las corridas guardadas en `runs/`).

---

## Arquitectura

```
 trayectoria v(t), ω(t) ──► θ_ref = ∫ω dt
                                 │
                                 ▼
          e_θ = wrap(θ_ref − θ)  ──►  P / PID de rumbo  ──►  ω_ref = ω_tray + corrección
                                                                   │
                                     cinemática (v, ω_ref) ──► RPM de referencia ×3
                                                                   │
   θ, ω ◄── Kalman (giroscopio + encoders) ◄── robot ◄── PID + feedforward por rueda (Assignment 1)
```

| Parte | Dónde corre | Descripción |
|---|---|---|
| Sensores y actuadores | Arduino Mega 2560 (`FutBot_fw_v5`) | Encoders, IMU BNO085, PWM con `{PWM,p1,p2,p3}`, telemetría a 50 Hz |
| Control, estimación y registro | Raspberry Pi 5 (Python, 50 Hz) | Kalman por rueda, Kalman de rumbo, control de rumbo P/PID, lazos de rueda, odometría, CSV y gráficas |
| Interfaz | Navegador (puerto 5003) | Trayectoria, modo, controlador, ganancias, gráficas en vivo, calibración |

### Controlador de orientación (`experiment.py`)

```
e_θ   = wrap(θ_ref − θ)                     normalizado a [−π, π]
ω_ref = ω_tray + Kp·e_θ + Ki·∫e_θ dt + Kd·(ω_tray − ω)
```

| Controlador | Kp [1/s] | Ki [1/s²] | Kd |
|---|---|---|---|
| Sin control (como la Assignment 1) | 0 | 0 | 0 |
| P | 3 | 0 | 0 |
| PID (reto extra) | 3 | 2 | 0.2 |

- `ω_tray` (feedforward) se puede desactivar en la interfaz: sin él, el P deja un error de ω/Kp en el círculo.
- Corrección limitada a ±2.5 rad/s, integral a ±1 rad/s con anti-windup.
- Cinemática diferencial en las 3 ruedas: `v1 = Lω`, `v2 = (√3/2)v + Lω`, `v3 = −(√3/2)v + Lω`.

### Estimación de la orientación (`estimator.py`)

Kalman con estado [θ, ω] que fusiona ω del **giroscopio** (σ 0.03 rad/s) y ω de los **encoders**
(σ 0.30 rad/s). Los encoders solos pierden 3-9 % del giro por patinaje; el giroscopio no lo ve.
El yaw del BNO085 se registra solo para comparar.

### Modo omni

Botón **Diferencial / Omni** en la interfaz. En omni el robot se traslada sin girar (cuadrado sin
detenerse en las esquinas, círculo de lado) y el controlador P/PID mantiene θ = 0°. Las referencias
omni (`OmniReference`) vienen de `tarea_velocidad_u3`.

### Recuperación y corrección de posición

- La referencia avanza con un tiempo propio τ (dτ = s·dt). Se **pausa** (s → 0 en 0.5 s) si
  |e_θ| > 25°, si el error de posición pasa de 12 cm, o si el robot está **bloqueado**
  (PWM aplicado − PWM del feedforward > 180 sumado en las 3 ruedas durante 0.25 s). Al soltarlo,
  corrige y **continúa donde se quedó**.
- Bloqueado: no se integra la traslación de los encoders (las ruedas patinan).
- Corrección de posición: términos de Kanayama en diferencial, proporcional hacia el punto de
  referencia en omni (máx. 0.25 m/s).

---

## Cómo correrlo

Desde el menú: escribir `robot` en la terminal y elegir **AMR Final U3**. O a mano:

```bash
cd ~/proyectos/robot_autonomo/Mobile_Final
./start.sh          # robot real (/dev/ttyACM0, firmware FutBot_fw_v5)
./start.sh demo     # robot virtual, sin hardware
./stop.sh
```

Interfaz: `http://10.42.0.1:5003` (hotspot FutBot) o `http://dron-upy.local:5003`.
Usa el entorno virtual de `../tarea_odometria/venv`.

1. **Calibrar en el piso** (gira ~8 s en su lugar y ajusta el feedforward). Repetir en cada piso.
2. Elegir modo, trayectoria, perfil de velocidad y controlador; **Iniciar corrida**.
3. No tocar el robot en los primeros 1.5 s (estima el sesgo del giroscopio; si se mueve, no arranca).

Cada corrida se guarda en `runs/<trayectoria>_<modo>_<control>_<fecha>/`: `data.csv`, `summary.json`
y las gráficas `orientation.png`, `wheels.png`, `velocity.png`, `xy.png`.

---

## Resultados en el robot real (2-dic-2026, chasis nuevo)

| Trayectoria | Sin control | P | PID |
|---|---|---|---|
| Círculo R 0.4 m, 0.3 m/s (e_θ RMS) | 6.1° | 1.3° | 0.7° |
| Cuadrado 0.6 m (e_θ RMS) | 13.2° (0.3 m/s) | 1.4° (0.6 m/s) | 0.7° (0.3 m/s) |
| Recta con perturbación (θ final / error final) | 38.7° / 44 cm | 0.1° / 7 cm | 2.9° / 1.9 cm |

- A 0.45-0.6 m/s el error de rumbo RMS se mantiene entre 0.8° y 1.5°.
- Modo omni: θ dentro de 2-5°, error final < 1 cm.
- Sostenido o girado a mano (hasta 60°) con recuperación: termina el cuadrado con < 2° y < 1 cm.

**Corridas que no se usan:** `spin_P_20261202_031545`, `circle_P_20261202_031734`,
`circle_PID_20261202_031750`, `circle_P_20261202_031936` (robot movido o detenido a mano antes de
tener la recuperación) y `square_P_20261202_031316` (el sesgo del giroscopio cambió durante la corrida).

## Archivos

| Archivo | Contenido |
|---|---|
| `config.py` | Constantes: geometría, ganancias, recuperación, seguridad |
| `experiment.py` | Una corrida: reposo, referencias, control de rumbo, recuperación, registro |
| `estimator.py` | Kalman por rueda, Kalman de rumbo, odometría, chequeos del giroscopio |
| `controller.py` | Controlador de rueda P/PID + feedforward (Assignment 1) |
| `kinematics.py` | Cinemática de 3 ruedas |
| `trajectories.py` | Referencias con rampas en S (diferencial y omni) |
| `link.py` / `fake_link.py` | Enlace serie con el Arduino / robot virtual |
| `app.py`, `ui.html` | Servidor Flask e interfaz web |
| `plots.py` | Gráficas de cada corrida |
| `reporte/` | Generador del informe y PDF |

**Nota de hardware (2-dic-2026):** con el chasis nuevo los motores 1 y 3 quedaron con la polaridad
invertida; se corrigió en el firmware (`MOTOR1_REVERSED = true`, `MOTOR3_REVERSED = false`).
