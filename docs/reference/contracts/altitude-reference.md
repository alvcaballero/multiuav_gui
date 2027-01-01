# Altura de una misión: respecto de qué

Reglas comunes en [README.md](README.md).

Cuando un waypoint dice «30 m», la GCS entiende **30 m sobre el punto de despegue**. Pero el que vuela es el robot, y
cada uno los mide desde **su** referencia. Si el robot arranca, se arma y despega en el mismo lugar, todas coinciden y no
se nota. Si no, vuela a otra altura sin que nadie avise.

## Los cuatro puntos que se confunden

| Punto | Qué es | Cuándo cambia |
| --- | --- | --- |
| **Despegue** | El suelo desde donde sale en ese vuelo | En cada vuelo |
| **Home** | A dónde vuelve con un RTL. Lo guarda el autopiloto | Al armar, y también con una orden |
| **Origen local** | El cero del marco interno del autopiloto (EKF) | Se fija al conseguir posición global, no en cada vuelo |
| **Base** | El lugar guardado en la GCS para planificar | Cuando lo edita el operador |

---

# Hoy

## Qué usa cada robot

La GCS manda el mismo número a todos (`altitude_ref: relative`, el valor por defecto), salvo a `aerostack2`, donde lo
convierte ella.

| Interface | Desde dónde mide el robot | Coincide con el despegue |
| --- | --- | --- |
| `px4_mavlink` | Home | Sí, salvo un home fijado a mano |
| `ardupilot_mavlink` | Home | Sí, salvo un home fijado y bloqueado |
| `dji_M300_PSDK`, `dji_M300` | Altura del despegue, según la definición del SDK | Sí |
| `px4_ros2` | El suelo de cada despegue (`MUAV_px4_offboard`) | Sí, medido en simulación |
| `px4_mavros` | Lo decide una biblioteca de a bordo | Sin verificar |
| `aerostack2` | Waypoints: el origen local. Despegue: donde está el dron | No; la GCS suma la `z` del suelo. Medido en simulación, también despegando 9 m más arriba que el origen |

PX4 y ArduPilot vuelven a poner el home donde están al armar. El origen local no se mueve, así que `MUAV_px4_offboard`
mide el suelo donde está apoyado (al iniciar el despegue y otra vez al armar) y suma ahí las alturas de la misión, la de
despegue y su techo (`max_flight_height`). No usa el home de PX4, pero el resultado es el mismo. Una misión que empieza
en el aire se mide desde el último despegue. Sin posición válida, el nodo no despega.

El nodo vuelve a casa al punto de su último despegue (`home_at_launch: true`, por defecto; probado solo con tests). El
`home` que la GCS guarda de `px4_ros2` es otra cosa: el origen local (`localOrigin`), que no se mueve. La altura que se
muestra («H») es sobre ese punto: después de aterrizar 9 m más arriba, un vuelo a 30 m del despegue se ve como 39 m.

Con `aerostack2` convierte la GCS al cargar y otra vez al iniciar (`missionEncodeAerostack2.js`): altura enviada = `z`
del dron en el suelo + altura pedida. Volver a casa es ir al último despegue, no al origen. **Despegar de
un suelo más alto o más bajo que el origen necesita nuestro arreglo** en `takeoff_plugin_position`: el original da el
despegue por bueno comparando la altura pedida con la `z` absoluta (más abajo no termina; más arriba termina antes). La
GCS no puede saber si el dron lo tiene. Volado hacia arriba (9 m), no hacia abajo. Su GPS da altura sobre el
**elipsoide**: se muestra con esa etiqueta y no entra en las comparaciones sobre el nivel del mar.

## Qué supone la GCS

**La suposición de base: el robot despega a la altura del terreno del primer waypoint.** El plan se calcula desde ahí y
no desde donde está el robot, para que dé siempre lo mismo. Si el robot sale de más arriba o más abajo, vuela toda la
misión corrido esa diferencia; el preflight lo avisa, pero nadie lo corrige.

**Las tareas siguientes del mismo robot despegan de donde terminó la anterior** (`takeoffsInOrder`), según su
`mode_landing`:

| Cómo termina la anterior | De dónde sale la siguiente |
| --- | --- |
| Vuelve a casa (1) | Del mismo despegue que la anterior |
| Vuelve al primer waypoint (3) | De ese waypoint |
| Aterriza, queda en el aire o no lo dice | De su último waypoint |

La regla es la misma para todas las interfaces.

| Parte | Qué supone |
| --- | --- |
| Terreno (`terrainProblems`) | Que el suelo de referencia es el del despegue de **cada tarea** (regla de arriba) |
| Mission Elevation, vista 3D y KML | Lo mismo que el chequeo de terreno |
| Separación entre drones (`separationProblems`) | Compara alturas **sobre el nivel del mar**: suma la cota del despegue de cada tarea. Si falta una cota, avisa «NO verificado» y la misión no sale sola |
| Separación en `POST /missions/validate` (XYZ, la usa el LLM) | Que todos despegan a la misma cota. La carga de la misión lo vuelve a comprobar bien |
| Planificador `builtin` | El operador pide altura **sobre el suelo de cada objetivo**; el plan la pasa a altura sobre el despegue con el mapa de elevación. Sin datos, suelo plano y un aviso |
| Relevo | Corrige la altura con el terreno, tarea por tarea: del despegue que tenía en el plan al que tiene en el relevo. Con los que ya vuelan compara sobre el nivel del mar; si falta una cota, solo en horizontal |
| Preflight | Rechaza si el robot está lejos del primer waypoint (50 m por defecto). Avisa si el terreno bajo el robot está más de 2 m por encima o por debajo del de ese waypoint, y entonces la misión no sale sola |
| Asistencia de obstáculos | La altura de lo que le falta volar a un `px4_ros2` solo se conoce si despegó del origen local; si no, compara solo en horizontal |
| Conversión a XYZ para los planificadores | Suelo plano: el origen tiene altura 0 |
| Simulación 4D del cliente | Corrige por terreno si tiene el perfil de elevación. Puede no coincidir con el servidor |

## Dónde falla

1. **Robot movido entre dos tareas** (por ejemplo, al cambiarle la batería). El plan supone que la siguiente sale de
   donde terminó la anterior, y el preflight solo compara la primera.
2. **El `home` de `px4_ros2` en la GCS es el origen local, no su último despegue.** Si T2 sale de otro lado, el dron
   vuelve a ese despegue, pero el mapa dibuja la vuelta al origen, y desde ahí se calculan también la ruta de un dron
   que está volviendo (`flyingRoutes`) y el orden de regreso al abortar.
3. **Despegar lejos del punto planificado** en una ladera: hasta 50 m de distancia se acepta, con un aviso si el
   desnivel pasa de 2 m, pero la altura no se corrige. El mapa tiene un punto cada 25 m: un escalón o una azotea no se
   ven. El `builtin` planifica desde donde está el robot, salvo en una misión con fecha o si se lo mueve después.
4. **Torres y obstáculos.** Una torre de 32 m mide 32 m desde **su** suelo, no desde el del despegue. Con suelo plano da
   igual; con desnivel, la distancia vertical a la torre está mal.

## Cómo lo hacen otros proyectos

Leído en su código (2026-12-31), sin probarlo en vuelo.

| Proyecto | Altura que recibe | Cómo la convierte |
| --- | --- | --- |
| PX4, modo Mission | Relativa al home, o AMSL | `altura + home.alt` (`get_absolute_altitude_for_item`). El home se vuelve a fijar al armar |
| `px4-ros2-interface-lib` (oficial de PX4) | Solo AMSL (`MissionFrame::Global`) | `globalToLocal` resta la cota del origen local (`ref_alt`) |
| MAVSDK | Misión: relativa al home. Offboard: relativa al home, AMSL o sobre el suelo, y hay que decir cuál | La convierte el autopiloto |
| Aerostack2, waypoints GPS (API de Python) | Relativa a un origen fijo | `z = altitude`, sin restar nada, con el aviso `CAUTION: using height from origin` |
| Aerostack2, despegue | Relativa a donde está el dron | Suma la `z` actual |
| DJI Waypoint V2 | Relativa al despegue (`relativeHeight`) | La convierte el autopiloto |
| **`MUAV_px4_offboard`** | Relativa al despegue | `down = suelo del despegue − altura`, con el suelo medido en el marco local en cada despegue |

Aerostack2 mide los waypoints desde un origen que no se mueve, como hacía antes `MUAV_px4_offboard`, pero lo avisa en el
código y su despegue sí es relativo a donde está el dron. PX4 en modo Mission y DJI miden desde el home o el despegue. El
relay de `MUAV_px4_offboard` recibe AMSL y no cambia: `on_relay_target` resta la cota del origen.

## Prueba pendiente

En simulación, el mismo plan con cada robot: T1 sale del suelo y aterriza en una plataforma 10 m más alta, se desarma, y
T2 pide 30 m. Se mide la altura sobre el suelo **inicial**: 40 m = mide desde el nuevo despegue, 30 m = desde el primero.

| Robot | Se espera, según el código | Medido |
| --- | --- | --- |
| `px4_mavlink` | 40 m | **39,1 m** con el aterrizaje 9,1 m más alto: 30 m sobre el **nuevo** despegue |
| `px4_ros2` | 40 m con el nodo actual | **38,9 m** con el aterrizaje 9,1 m más alto: 30 m sobre el **nuevo** despegue |
| `px4_ros2`, nodo anterior | 30 m | **30 m** con el aterrizaje 9,1 m más alto: 21 m sobre el nuevo despegue |
| `px4-ros2-interface-lib` | Depende de quien convierte: solo acepta AMSL | **39,1 m** sumando los 30 m al home de PX4 leído después de despegar |
| DJI | 40 m, según el SDK | — |

`px4_mavlink` (2026-12-31, PX4 SITL y Gazebo, `montana_viena`, en una ladera en lugar de una plataforma): el home pasó de
231,2 a 240,3 m AMSL al armar para T2, y T2 voló a 270,3 m. Gazebo dio la misma diferencia. Un vuelo anterior, con el
suelo de colisión 1,2 m por debajo del visible, dio también 30 m sobre el nuevo despegue.

`px4_ros2` **con el nodo anterior** (2026-12-31, mismo escenario, `offboard_mission_bt`): T1 y T2 volaron a unos 261 m
AMSL, 30 m sobre el origen del EKF, que no se movió. En T2 el nodo dio el despegue por terminado **1 s después de armar,
todavía en el suelo**: su `takeoff_height` (3 m) también se medía desde el origen y el dron ya estaba 9 m por encima. Al
subir se corrió cerca de 1 m hacia el origen. Eso se corrigió en `offboard_mission_bt` y se comprobó repitiendo el vuelo.

Después de esa medición, `offboard_mission_bt`, `offboard_mission` y `uav_mock` pasaron a medir **todo** desde cada
despegue, waypoints incluidos. Comprobado en vuelo con `offboard_mission_bt` (2026-12-31, mismo escenario): T1 a 261,3 m
AMSL y T2 a 270,2, 38,9 m sobre el suelo inicial, con el despegue terminado ya en el aire. `offboard_mission` y `uav_mock`
solo tienen pruebas unitarias.

`px4-ros2-interface-lib` (2026-12-31, mismo escenario, nodo `height_test` del paquete `muav_px4_modes`, sin la GCS): en
T2 leyó el home en 240,3 m AMSL y el origen del EKF en 231,2, y voló a 270,3 m. PX4 movió el home al armar igual que por
MAVLink: un nodo de ROS 2 también puede medir desde el despegue si suma al home y no al origen.

---

# Ideal

## Decisión propuesta

1. **La altura de una misión es sobre el suelo del despegue de esa tarea**, no sobre el home. Es lo que el operador
   entiende y lo que ya hacen DJI y MAVLink en el caso normal. El home queda solo para volver.
2. **Si el software del robot es nuestro, se adapta el robot**, como se hizo con `MUAV_px4_offboard`: la GCS manda lo mismo
   a todos y no necesita saber desde dónde mide cada uno.
3. **Todo lo que compara robots, terreno u obstáculos usa un solo marco** (AMSL). Nunca se restan alturas relativas de
   dos despegues distintos.

**Solo si aparece un robot que no se puede adaptar**: su interface (categoría) declararía desde dónde mide, con uno de
tres modos, y la GCS convertiría al mandar la misión. Hoy solo lo necesita `aerostack2` (`local_origin`), y lo resuelve
su propio encoder; si aparece otro, conviene declararlo en la interface.

| Modo | Mide desde | Altura que mandaría la GCS |
| --- | --- | --- |
| `takeoff` | El suelo del despegue de ese vuelo; incluye el home que se fija al armar | La pedida |
| `local_origin` | Un origen que no se mueve al despegar otra vez | La pedida + (altura del robot en el suelo − altura del origen) |
| `amsl` | El nivel del mar | La pedida + altura AMSL del robot en el suelo |

Iría en la interface y no en el modelo porque depende del software que recibe la misión, no del robot. La conversión
cubre solo los waypoints: las alturas propias del software de a bordo (despegue, techo) no pasan por la GCS.

| Alternativa | A favor | En contra |
| --- | --- | --- |
| **Relativa al despegue** (propuesta) | Precisa cerca del despegue; es lo que ya hacen los autopilotos | A un robot que mida desde otro lado hay que corregirlo en cada despegue |
| Todo en AMSL | Un solo marco, sin ambigüedad | El GPS y el mapa de elevación tienen metros de error; las misiones de DJI solo aceptan altura relativa |
| Sobre el terreno | Natural para inspeccionar | Necesita buen terreno o sensor, y no todos lo soportan |

## Cómo se corregiría

En un robot que no mide desde el despegue, con él en el suelo y antes de despegar:

```
desvío         = altura actual del robot − altura de su referencia
altura enviada = altura pedida + desvío
```

Las dos alturas salen del **mismo robot**, así que el error común del GPS se cancela y no hace falta el mapa de
elevación. Si el origen quedó 10 m más abajo, el desvío es +10: se piden 30 y se mandan 40.

Para home y despegue de DJI el desvío debería dar cerca de 0, porque se fijan ahí mismo. Si no da eso, es una alarma.

Entre dos robots sí hace falta la cota de cada despegue: la del mapa de elevación, la misma fuente para los dos.

## Reglas

| Momento | Regla |
| --- | --- |
| Planificar | El plan guarda la cota del suelo de cada despegue y de dónde salió |
| Preflight | Desvío mayor que la tolerancia y no corregible: error. Referencia desconocida: aviso, y no sale solo |
| Entre tareas | Se vuelve a calcular en cada despegue |
| En vuelo | Un salto de la referencia es un incidente |

La tolerancia hay que medirla; 2 m es un punto de partida razonable, no un dato.

## Formato

```json
{
  "altitudeRef": { "type": "local_origin", "lat": 37.41, "lon": -6.0, "amsl": 13.2 },
  "altitude": { "takeoff": 32.1, "amsl": 55.3 }
}
```

## Orden sugerido

1. Hacer la «Prueba pendiente» con DJI.
2. Preflight antes de cada tarea, no solo de la primera.
3. Torres con el despegue de cada tarea (el terreno ya lo hace).
4. Probarlo en SITL en una ladera, con dos drones a distinta cota y uno movido después de encenderlo.
