# capytown_esan — RC-1 "La Manzana del Tambo"

Paquete ROS 2 (Humble, ament_python) para el reto RC-1: cinemática del Yahboom
MicroROS-Pi5, odometría y **calibración del track efectivo `b_eff`**.

Versión de referencia para enseñar y apoyar a los grupos. Foco del material: que
los alumnos entiendan y ejecuten bien la calibración de `b_eff`, que es donde está
el grueso de la nota (setup + calibración = 9 de 11 puntos técnicos).

---

## 1. Contenido del paquete

```
capytown_esan/
├── capytown_esan/
│   ├── teleop_key.py        # mover el robot a mano (verificar bringup)
│   ├── calibrate_beff.py    # CALIBRACION de b_eff (pieza central)
│   └── error_odom.py        # analisis del bag + grafica (referencia del entregable)
├── config/
│   └── wheel_params.yaml    # r, b_eff (wheel_separation), ticks/rev
├── launch/
│   └── bringup.launch.py    # arranque (wrapper del bringup de Yahboom)
├── package.xml
├── setup.py
└── README.md
```

---

## 1b. Arquitectura — ¿de qué depende?

El paquete es **independiente a nivel de compilación**: usa solo mensajes estándar
de ROS 2 (`geometry_msgs/Twist`, `nav_msgs/Odometry`) y tópicos estándar
(`/cmd_vel`, `/odom`, `/tf`). **No depende de ningún mensaje custom de Yahboom**,
así que se compila en un workspace propio y limpio (`~/ros2_ws`), sin tocar el
workspace del robot.

```
  [ capytown_esan ]  --/cmd_vel-->  [ capa de hardware ]
  teleop / calibrate <--/odom,/tf--  driver que habla al ESP32
  (workspace del alumno)             (Yahboom, o el SIMULADOR fake_robot)
            \________ mismo ROS_DOMAIN_ID, puro DDS ________/
```

Para mover el **robot real** se necesita que *algo* publique `/odom` y consuma
`/cmd_vel` — eso es el driver de Yahboom (corre en su propio contenedor). No
comparten workspace; se comunican por tópicos en el mismo `ROS_DOMAIN_ID`.

Para **desarrollar, enseñar y probar sin robot**, este paquete trae su propio
simulador (`fake_robot`) — ver §9. Así el pipeline completo corre 100% en el
workspace del alumno, sin nada de Yahboom.

## 2. Instalación

```bash
# 1) Colocar el paquete en el workspace
cd ~/ros2_ws/src
# (copiar/clonar aqui la carpeta capytown_esan)

# 2) Compilar
cd ~/ros2_ws
colcon build --packages-select capytown_esan
source install/setup.bash

# 3) Verificar que ROS2 lo ve
ros2 pkg executables capytown_esan
# Debe listar: calibrate_beff, teleop_key, error_odom
```

> **ROS_DOMAIN_ID:** cada grupo tiene un número único (G1→1, … G10→10). Expórtalo
> en **cada terminal** antes de cualquier comando ROS 2:
> ```bash
> export ROS_DOMAIN_ID=<n>
> ```
> Sin esto, los 10 robots comparten red DDS y se produce caos (los `/cmd_vel` de
> un grupo mueven el robot de otro).

---

## 3. Arranque y verificación (hazlo SIEMPRE primero)

```bash
ssh capybara@<IP_DEL_PI5>
export ROS_DOMAIN_ID=<n>
ros2 launch capytown_esan bringup.launch.py
```

En otra terminal (recuerda re-exportar `ROS_DOMAIN_ID=<n>`):

```bash
ros2 topic hz /odom        # debe dar ~50 Hz
ros2 topic echo /odom --once
ros2 run tf2_tools view_frames   # debe aparecer odom -> base_link
```

### ⚠️ Si `/odom` no publica o el robot no se mueve — léelo, ahorra horas

Esto **no es problema de calibración, es de setup**, y es la causa #1 de frustración
en esta plataforma:

1. **ROS_DOMAIN_ID:** ¿lo exportaste en ESTA terminal? El agente micro-ROS y la app
   deben estar en el **mismo dominio**. Si el agente quedó en otro dominio (p.ej. 0),
   los tópicos se listan pero **no fluyen datos** y `/cmd_vel` se publica al vacío.
2. **Reset del ESP32:** después de lanzar el agente, **presiona el botón RESET del
   ESP32** para que establezca sesión micro-ROS. Si no, `/odom` no publica y los
   motores no responden. Hay que hacerlo en **cada encendido**.
3. **Prueba que el robot se mueva** con el teleop antes de calibrar:
   ```bash
   ros2 run capytown_esan teleop_key
   ```

---

## 4. Calibración de `b_eff` (lo importante)

### 4.1. Qué es y por qué importa

El modelo diferencial usa `omega = (v_der − v_izq) / b_eff`. El `b_eff` (track
**efectivo**) es la separación de ruedas que hace que el modelo coincida con la
realidad. Como el skid-steer **gira patinando** las ruedas de lado, rota *menos*
de lo que un modelo sin slip predice; por eso `b_eff` es **mayor** que el ancho
físico (típicamente ~1.4 × el ancho ≈ 0.24 m). Si `b_eff` está mal, la odometría
estima mal cada giro y el cuadrado no cierra.

### 4.2. El protocolo (UMBmark simplificado)

1. El robot gira en sitio hasta que la **odometría** marca 360°.
2. Tú mides el ángulo **físico real** con transportador.
3. Corrección:

   ```
   b_eff_nuevo = b_eff_actual × (360 / ángulo_medido)
   ```

   - Giró de **menos** (medido < 360) → `b_eff` muy pequeño → **AUMENTA**.
   - Giró de **más** (medido > 360) → `b_eff` muy grande → **REDUCE**.
4. Escribe `b_eff_nuevo` en `wheel_params.yaml`, **relanza el bringup**, y repite.
   Converge en 3-4 iteraciones (<1 %).

**Ejemplo:** `b_eff=0.24`, odom dice 360° pero físicamente giró 350°:
`b_eff_nuevo = 0.24 × 360/350 = 0.2469 m`.

### 4.3. Cómo correr el script

```bash
# en la mesa, antes de la pista. Marca una linea de referencia en el robot Y el piso.
export ROS_DOMAIN_ID=<n>
ros2 run capytown_esan calibrate_beff --ros-args \
    -p b_eff:=0.24 \
    -p target_angle_deg:=360.0 \
    -p angular_vel:=0.5
```

El script: gira hasta que `/odom`=360° → para → te pide el ángulo medido → calcula
y muestra el `b_eff` corregido y la dirección → lo registra en `calibration_log.csv`
(lo exige la rúbrica). Luego:

1. Edita `config/wheel_params.yaml` → `wheel_separation: <b_eff nuevo>`.
2. Relanza el bringup (para que la odometría use el nuevo valor).
3. Vuelve a correr `calibrate_beff` con `-p b_eff:=<nuevo>` para verificar.

> **Por qué hay que relanzar el bringup entre iteraciones:** la odometría usa el
> `b_eff` que tenía al arrancar. Si solo cambias el YAML pero no relanzas, sigue
> usando el viejo y "no mejora nada".

### 4.4. Errores comunes (los que verás en los grupos)

1. **Corregir al revés.** Regla: giró de menos → sube `b_eff`; giró de más → bájalo.
2. **No aplicar el valor:** calibran pero no editan el YAML ni relanzan el bringup.
3. **Medir el ángulo a ojo:** marca líneas claras y mide con cuidado. Tip: girar
   3×360°=1080° y medir el sobrante da más resolución.
4. **Calibrar en otro piso** que el de la pista → el slip depende de la fricción,
   el `b_eff` cambia. Calibrar en la misma superficie.
5. **Girar muy rápido** → más slip, menos repetible. Usar 0.5 rad/s y batería cargada.
6. **Confundir `b_eff` con `wheel_radius`:** `b_eff` arregla los GIROS, no la
   distancia en recta. Si las rectas derivan, es el radio de rueda (no se calibra en RC-1).
7. **Verificar dónde se consume `b_eff`:** si la odometría se calcula en el firmware
   del ESP32, editar el YAML del Pi podría no tener efecto. Confírmalo.

---

## 5. Recorrido del cuadrado y captura de datos

```bash
# Dibuja con cinta un cuadrado de 1.0 x 1.0 m. Marca posicion y orientacion inicial.
export ROS_DOMAIN_ID=<n>
ros2 bag record /odom /cmd_vel /tf -o tambo_G<n>_run1

# Mover: avanzar 1 m a 0.1 m/s (~10 s) y girar 90 deg a 0.5 rad/s (~3.14 s), x4 lados, x3 vueltas
ros2 topic pub --rate 10 --times 100 /cmd_vel \
    geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}" ; \
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

ros2 topic pub --rate 10 --times 32 /cmd_vel \
    geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.5}}" ; \
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
# (frenar con Twist cero entre comandos). 3 vueltas SIN detener al robot.
```

Detén el bag con Ctrl+C al terminar. Repite para run2 y run3.

---

## 6. Análisis (error_odom.py)

```bash
ros2 run capytown_esan error_odom tambo_G<n>_run1 1.0
# genera tambo_G<n>_run1_trayectoria.png e imprime el error de cierre en cm
```

> `error_odom.py` es **el entregable que escriben los alumnos** (Apéndice B del
> enunciado). La versión aquí incluida es de referencia para enseñar/corregir.

---

## 7. Preparación de la defensa — banco Categoría B (b_eff)

- **¿Qué es el protocolo UMBmark simplificado? ¿Por qué 360° y no 90°?** Giramos
  una vuelta completa para **amplificar** el error angular y poder medirlo bien;
  con 90° el error es chico y el transportador no lo resuelve.
- **Odom reporta 360° pero giró 350°: ¿b_eff grande o pequeño? ¿cómo corregir?**
  Pequeño → hay que **aumentarlo** (`b_eff×360/350`). Con un `b_eff` mayor, el
  modelo predice menos giro por la misma diferencia de ruedas, así que para llegar
  a 360° en odom el robot gira físicamente más.
- **¿Mismo b_eff en otro piso?** No necesariamente: el slip lateral depende de la
  fricción de la superficie, y `b_eff` es efectivo, no geométrico.
- **Track físico W vs track efectivo b_eff:** `W` es la separación real medida con
  regla; `b_eff` es el valor que hace coincidir el modelo con la realidad, y es
  **mayor** por el slip del skid-steer.

---

## 9. Modo simulación — probar TODO sin robot (workspace independiente)

El nodo `fake_robot` simula el carro: suscribe `/cmd_vel`, publica `/odom` y el tf
`odom→base_link`. Modela el desajuste del skid-steer con dos parámetros:
`wheel_separation` (el `b_eff` que *cree* la odometría) y `b_eff_true` (el track
efectivo real, oculto). La rotación física avanza a `omega_cmd × (b_eff_model/b_eff_true)`,
así que `/odom` y la realidad divergen igual que en el robot real.

```bash
# Terminal 1 — simulador (con un b_eff real distinto del modelo, para que haya error)
ros2 launch capytown_esan sim.launch.py b_eff_true:=0.27

# Terminal 2 — manejar y ver que /odom se mueve
ros2 run capytown_esan teleop_key
ros2 topic hz /odom

# Demostrar la calibración SIN robot:
ros2 run capytown_esan calibrate_beff --ros-args -p b_eff:=0.24
#   - gira hasta que /odom marque 360
#   - lee el ángulo físico real:  ros2 topic echo /true_yaw_deg   (hace de "transportador")
#   - métele ese ángulo -> debe devolver b_eff ≈ 0.27 (recupera el b_eff_true)
```

Esto sirve para que los alumnos entiendan la calibración y prueben su código antes
de tocar el robot, en un workspace totalmente aparte.

## 8. Entregable RC-1 (checklist)

- [ ] `config/wheel_params.yaml` con el `b_eff` final.
- [ ] `capytown_esan/error_odom.py` (escrito por el grupo).
- [ ] `bags/tambo_G<n>_run1..run3`.
- [ ] `calibration_log.csv` (lo genera `calibrate_beff`).
- [ ] `plots/trayectoria_run1..3.png`.
- [ ] `informe.pdf` (1 pág): predicción, tabla de errores, causa raíz, propuesta.
- [ ] `README.md` con nombres, ROS_DOMAIN_ID y `b_eff` final. Tag `v1.0-rc1`.
