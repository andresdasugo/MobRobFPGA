# MobRobFPGA - Robot móvil sobre FPGA

Robot móvil de orugas controlado por una FPGA **DE0-Nano (Cyclone IV E)** con un procesador
**Nios II/f** y el sistema operativo de tiempo real **FreeRTOS**.
Proyecto de la Universidad Pedagógica y Tecnológica de Colombia (UPTC), grupo GIRA.

| Carpeta | Contenido |
|---|---|
| `ROB3D/` | Proyecto actual: hardware (Quartus/Qsys), firmware v2.0, simulador, herramientas y manual |
| `ROVER5/` | Proyecto anterior (chasis Rover 5), firmware 1.x |

## Firmware ROB3D v2.0

- **Todos los sensores:** 4 encoders de cuadratura, 8 ultrasonidos MaxBotix, acelerómetro ADXL345,
  ADC de 8 canales (batería/corriente), GPS NMEA, switches y pulsadores.
- **Todos los actuadores:** 4 motores (sentido y PWM independientes por oruga) y 8 LEDs de estado.
- **5 controladores de pose comparables:** PID, Lyapunov (Aicardi), coordenadas polares
  (Astolfi/Siegwart), modos deslizantes (SMC) y lógica difusa (Takagi-Sugeno);
  y **2 controladores de oruga:** lazo abierto (feedforward) y PI de 2 grados de libertad.
- **6 modos:** GOAL, SQUARE, PATH, IDENT (identificación de motores), WHEEL (prueba de lazo) y MANUAL.
- **Registro de datos autodescriptivo** por radio XBee (`$EXP`, `$PAR`, `$TEL`, `$SEN`, `$SUM`...),
  copia en SDRAM con descarga `DUMP`, índices de desempeño (IAE, ISE, ITAE, esfuerzo...).
- **66 parámetros ajustables por radio** (`SET nombre valor`) sin recompilar.

## Inicio rápido

```bash
# 1) Simulador y pruebas (PC con gcc y make)
cd ROB3D/software/sim
make test            # 34 pruebas unitarias
make run             # experimentos simulados -> resultados/
./check_firmware.sh  # verifica que todo el firmware compile con las cabeceras del BSP

# 2) Analizar resultados (Python 3 + numpy + matplotlib)
cd ../tools
pip install -r requirements.txt
python analyze_experiments.py ../sim/resultados/comparar_goal.txt --out analisis

# 3) Robot real: compilar ROB3D.qpf en Quartus 13.1, generar el BSP y compilar ROB3D en
#    Nios II SBT (configuracion Release), y conectar la estacion base:
python rover_logger.py --port COM5     # luego: CTRL SMC, START, DUMP...
```

## Documentación

El manual completo para principiantes está en
[`ROB3D/docs/Manual_Software_ROB3D.docx`](ROB3D/docs/Manual_Software_ROB3D.docx)
(conceptos básicos, hardware, puesta en marcha, arquitectura, cada archivo, sensores,
controladores con sus ecuaciones, comandos, formato de registro, calibración, solución de
problemas, cómo extender el código y resultados de simulación).
Se regenera con `python make_figures.py` y `node build_manual.js` dentro de `ROB3D/docs`.

> El firmware v2.0 se verificó por compilación y simulación; antes de los experimentos siga la
> lista de verificación del manual (sección 4.7) y la calibración (capítulo 18) en el robot real.
